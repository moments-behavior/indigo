#include "robot_base.h"
#define ENET_IMPLEMENTATION
#include "FrameBuffer.h"
#include "IconsForkAwesome.h"
#include "ctrl_generated.h"
#include "curr_utils.h"
#include "enet_thread.h"
#include "global.h"
#include "gx_helper.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "js_helper.h"
#include "math.h"
#include "mujoco_helper.h"
#include "network.h"
#include "parameters.h"
#include "robot_control.h"
#include "spdlog/async.h"
#include "spdlog/sinks/daily_file_sink.h"
#include "spdlog/spdlog.h"
#include "task_gui.h"
#include "trial_generator.h"
#include "utility.h"
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
#include <ImGuiFileDialog.h>
#include <chrono>
#include <enet/enet.h>
#include <misc/cpp/imgui_stdlib.h> // for InputText(std::string&)
#include <stdio.h>
#include <string.h>

struct DragTeleport {
    bool dragging = false;
    int body = -1;
    mjtNum grab_point[3] = {0, 0, 0}; // world point at initial click
    mjtNum plane_n[3] = {0, 0, 1};    // plane normal; here a world Z-plane
    int free_qpos_adr = -1;           // qpos address for free joint (pos+quat)
};

static DragTeleport g_drag;

// Return qpos address of a FREE joint owned by this body, or -1 if none
static int body_free_qpos_adr(const mjModel *m, int bodyid) {
    if (bodyid < 0 || bodyid >= m->nbody)
        return -1;
    int jadr = m->body_jntadr[bodyid];
    int jnum = m->body_jntnum[bodyid];
    for (int j = jadr; j < jadr + jnum; ++j) {
        if (m->jnt_type[j] == mjJNT_FREE)
            return m->jnt_qposadr[j];
    }
    return -1;
}

// Ray-plane intersection: P(t) = ro + t*rd; solve dot(n, (p0 - ro)) / dot(n,
// rd)
static bool ray_plane_intersect(const mjtNum ro[3], const mjtNum rd[3],
                                const mjtNum p0[3], const mjtNum n[3],
                                mjtNum outP[3]) {
    mjtNum denom = mju_dot3(n, rd);
    if (mju_abs(denom) < 1e-9)
        return false;
    mjtNum r0p0[3];
    mju_sub3(r0p0, p0, ro);
    mjtNum t = mju_dot3(n, r0p0) / denom;
    if (t < 0)
        return false;
    mju_addScl3(outP, ro, rd, t);
    return true;
}

static inline void ComputeViewportInImage(const ImVec2 &imgMin,
                                          const ImVec2 &imgSz, int fbW, int fbH,
                                          ImVec2 &vpMin, ImVec2 &vpSz) {
    vpMin = imgMin;
    vpSz = imgSz;
    if (imgSz.x <= 0.0f || imgSz.y <= 0.0f || fbW <= 0 || fbH <= 0)
        return;

    const double aspect_fb = (double)fbW / (double)fbH;
    const double aspect_draw = (double)imgSz.x / (double)imgSz.y;

    if (aspect_draw > aspect_fb) {
        float wantW = (float)((double)imgSz.y * aspect_fb);
        float padX = 0.5f * (imgSz.x - wantW);
        vpMin.x += padX;
        vpSz.x = wantW;
    } else if (aspect_draw < aspect_fb) {
        float wantH = (float)((double)imgSz.x / aspect_fb);
        float padY = 0.5f * (imgSz.y - wantH);
        vpMin.y += padY;
        vpSz.y = wantH;
    }
}

static inline int PickGeom_01(const mjModel *m, const mjData *d,
                              const mjvOption *vopt, const mjvScene *scn,
                              const ImVec2 &vpMin, const ImVec2 &vpSz,
                              double aspect_fb, bool flipY) {
    ImGuiIO &io = ImGui::GetIO();
    ImVec2 local(io.MousePos.x - vpMin.x, io.MousePos.y - vpMin.y);
    if (local.x < 0 || local.y < 0 || local.x > vpSz.x || local.y > vpSz.y)
        return -1;

    double relx = (double)local.x / (double)vpSz.x;
    double rely = (double)local.y / (double)vpSz.y;
    if (flipY)
        rely = 1.0 - rely;

    int selgeom = -1, selflex = -1, selskin = -1;
    mjtNum selpnt[3];
    mjv_select(m, d, vopt, aspect_fb, relx, rely, scn, selpnt, &selgeom,
               &selflex, &selskin);
    return selgeom;
}

int main(int argc, const char **argv) {
    std::filesystem::path cwd = std::filesystem::current_path();
    std::string delimiter = "/";
    std::vector<std::string> tokenized_path = string_split(cwd, delimiter);
    std::string indigo_root_dir_str =
        "/home/" + tokenized_path[2] + "/indigo_data";
    prepare_application_folders(indigo_root_dir_str);
    std::string my_logger_name = indigo_root_dir_str + "/logs/indigo.csv";
    auto my_logger = spdlog::daily_logger_mt<spdlog::async_factory>(
        "indigo", my_logger_name);
    my_spdlog_custom_flags();
    if (enet_initialize() != 0) {
        printf("Network innitialize failed.");
    }
    std::string batch_convert_input_dir = indigo_root_dir_str + "/curriculum";
    std::string batch_convert_output_dir = indigo_root_dir_str;

    ENetPeer *orange_connection = nullptr;
    EnetContext client;
    if (enet_initialize(&client, 0, 2)) {
        printf("Network Initialized!\n");
    }
    ShelterContext shelter_context = {.offline = false,
                                      .network_on = false,
                                      .entry_open = true,
                                      .peer = nullptr};

    JoystickState *joystick_state = new JoystickState;
    joystick_state->is_connected = false;
    joystick_state->is_enabled = false;

    u32 win_width = 1920;
    u32 win_height = 1080;
    // window
    gx_context *window = (gx_context *)malloc(sizeof(gx_context));
    *window =
        (gx_context){.swap_interval = 1, // use vsync
                     .width = win_width,
                     .height = win_height,
                     .render_target_title = (char *)malloc(100), // window title
                     .glsl_version = (char *)malloc(100)};
    render_initialize_target(window);
    FrameBuffer sceneBuffer(win_width, win_height);

    RobotRig *robot_rig = new RobotRig;
    initialize_robot_rig_2c349(robot_rig);
    load_robot_configs(robot_rig,
                       "config/2c349_robots_2026_01_22_manual_rotation");
    // load_robot_configs(robot_rig, "config/2c349_robots2");

    bool show_debug_window = false;
    bool robot_activate = false;
    bool robot_offline = false;
    bool merge_load = false;
    bool obstacle_is_container = true;

    flatbuffers::FlatBufferBuilder builder(256);
    Trial interactive_trial;

    int selected_trial = -1;
    std::string trial_name;

    mj_context mj_c;
    initialize_mujoco_data(&mj_c,
                           "mujoco_rig_twin/assets/2c349/full_scene.xml");

    set_mujoco_scene(&mj_c);
    set_mujoco_camera(&mj_c);
    mjcb_control = my_controller;

    initialize_default_scene_objects(robot_rig, &mj_c);

    Curriculum *curriculum = new Curriculum;
    // generate_train_fetch(curriculum);
    // generate_test_zoffset(curriculum);
    generate_test_zoffset(curriculum);

    intialize_mujoco_objects(robot_rig, mj_c, curriculum->active_obstcle);

    bool orange_connected = false;
    bool show_batch_converter = false;
    ImGuiIO &io = ImGui::GetIO();
    (void)io;
    my_logger->info("init");

    bool curr_old_format = false;
    bool curr_disable_lo = false;
    CamCmd g_last_command;
    bool quit_enet = false;

    std::thread enet_thread = std::thread(
        &create_enet_thread, &client, std::ref(orange_connection),
        &shelter_context, &g_last_command, robot_rig, curriculum, &quit_enet);

    while (!glfwWindowShouldClose(window->render_target)) {
        step_mujoco(&mj_c);
        create_new_frame();
        {
            ImGui::Begin("Scene");
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));

            ImGui::BeginChild("GameRender", ImVec2(0, 0), false,
                              ImGuiWindowFlags_NoScrollbar |
                                  ImGuiWindowFlags_NoScrollWithMouse);

            ImGuiIO &io = ImGui::GetIO();

            // --- UI and framebuffer sizes ---
            ImVec2 avail_ui = ImGui::GetContentRegionAvail();
            int fbW = (int)floorf(avail_ui.x);
            int fbH = (int)floorf(avail_ui.y);
            if (fbW < 1)
                fbW = 1;
            if (fbH < 1)
                fbH = 1;

            // --- resize FBO if needed ---
            if (sceneBuffer.width() != fbW || sceneBuffer.height() != fbH)
                sceneBuffer.RescaleFrameBuffer(fbW, fbH);

            // --- update scene ---
            mjv_updateScene(mj_c.m, mj_c.d, &mj_c.opt, nullptr, &mj_c.cam,
                            mjCAT_ALL, &mj_c.scn);

            // (optional) highlight current selection
            static int s_selected_body = -1;

            if (s_selected_body >= 0) {
                for (int i = 0; i < mj_c.scn.ngeom; ++i) {
                    mjvGeom &G = mj_c.scn.geoms[i];
                    if (G.objtype != mjOBJ_GEOM)
                        continue;

                    int gid = G.objid;
                    if (gid < 0 || gid >= mj_c.m->ngeom)
                        continue;

                    if (mj_c.m->geom_bodyid[gid] == s_selected_body) {
                        // blend each channel slightly toward white
                        // (subtle brighten)
                        float blend = 0.15f; // 0=no change, 1=full white
                        for (int c = 0; c < 3; c++) {
                            G.rgba[c] =
                                (1.0f - blend) * G.rgba[c] + blend * 1.0f;
                        }

                        // gentle emission bump
                        G.emission = std::min(1.0f, G.emission + 0.15f);
                    }
                }
            }

            // --- render to FBO ---
            sceneBuffer.Bind();
            glViewport(0, 0, fbW, fbH);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            mjrRect view = {0, 0, fbW, fbH};
            mjr_render(view, &mj_c.scn, &mj_c.con);
            sceneBuffer.Unbind();

            // --- draw the texture upright (flip V) ---
            ImGui::Image((ImTextureID)(intptr_t)sceneBuffer.getFrameTexture(),
                         ImVec2((float)fbW, (float)fbH), ImVec2(0, 1),
                         ImVec2(1, 0));

            // authoritative rect of the drawn image
            ImVec2 imgMin = ImGui::GetItemRectMin();
            ImVec2 imgMax = ImGui::GetItemRectMax();
            ImVec2 imgSz = ImVec2(imgMax.x - imgMin.x, imgMax.y - imgMin.y);

            ImGui::SetItemAllowOverlap();
            ImGui::SetCursorScreenPos(imgMin);
            ImGui::InvisibleButton("##scene_hitbox", imgSz,
                                   ImGuiButtonFlags_MouseButtonLeft |
                                       ImGuiButtonFlags_MouseButtonRight |
                                       ImGuiButtonFlags_MouseButtonMiddle);

            const bool hovered = ImGui::IsItemHovered(
                ImGuiHoveredFlags_AllowWhenBlockedByActiveItem);
            const bool focused =
                ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);

            // --- compute effective viewport inside the image for
            // picking ---
            ImVec2 vpMin, vpSz;
            ComputeViewportInImage(imgMin, imgSz, fbW, fbH, vpMin, vpSz);

            // --- mouse-driven camera controls ---
            bool cam_changed = false;
            if (hovered && focused) {
                const float norm = (vpSz.y > 0.f) ? (1.0f / vpSz.y) : 1.0f;
                float extent = (float)mj_c.scn.scale;
                if (extent <= 1e-6f)
                    extent = 1.0f;

                const float ROT_K = 2.0f * norm;          // LMB orbit
                const float PAN_K = 1.0f * extent * norm; // RMB pan
                const float ZOOM_DRAG_K = 0.5f * norm;    // MMB drag zoom
                const float ZOOM_WHEEL_K = 0.012f;        // wheel zoom

                float mod = (io.KeyShift ? 5.0f : 1.0f);
                ImVec2 d = io.MouseDelta;

                // Orbit (LMB)
                if (ImGui::IsMouseDown(ImGuiMouseButton_Left) && (d.x || d.y)) {
                    mjv_moveCamera(mj_c.m, mjMOUSE_ROTATE_H,
                                   (mjtNum)(+ROT_K * mod * d.x), 0, &mj_c.scn,
                                   &mj_c.cam);
                    mjv_moveCamera(mj_c.m, mjMOUSE_ROTATE_V, 0,
                                   (mjtNum)(ROT_K * mod * d.y), &mj_c.scn,
                                   &mj_c.cam);
                    cam_changed = true;
                }
                // Pan (RMB)
                if (ImGui::IsMouseDown(ImGuiMouseButton_Right) &&
                    (d.x || d.y)) {
                    mjv_moveCamera(mj_c.m, mjMOUSE_MOVE_H,
                                   (mjtNum)(+PAN_K * mod * d.x), 0, &mj_c.scn,
                                   &mj_c.cam);
                    mjv_moveCamera(mj_c.m, mjMOUSE_MOVE_V, 0,
                                   (mjtNum)(+PAN_K * mod * d.y), &mj_c.scn,
                                   &mj_c.cam);
                    cam_changed = true;
                }
                // Zoom drag (MMB)
                if (ImGui::IsMouseDown(ImGuiMouseButton_Middle) &&
                    d.y != 0.0f) {
                    mjv_moveCamera(mj_c.m, mjMOUSE_ZOOM, 0,
                                   (mjtNum)(-ZOOM_DRAG_K * mod * d.y),
                                   &mj_c.scn, &mj_c.cam);
                    cam_changed = true;
                }
                // Wheel zoom
                if (io.MouseWheel != 0.0f) {
                    mjv_moveCamera(
                        mj_c.m, mjMOUSE_ZOOM, 0,
                        (mjtNum)(-ZOOM_WHEEL_K * mod * io.MouseWheel),
                        &mj_c.scn, &mj_c.cam);
                    cam_changed = true;
                    ImGui::SetScrollY(ImGui::GetScrollY()); // consume scroll
                }

                // Double-click LMB to select a geom

                if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    const double aspect_fb = (double)fbW / (double)fbH;
                    const bool flipY = true; // Image uv0=(0,1), uv1=(1,0)

                    int gid = PickGeom_01(mj_c.m, mj_c.d, &mj_c.opt, &mj_c.scn,
                                          vpMin, vpSz, aspect_fb, flipY);

                    if (gid >= 0) {
                        int bid = mj_c.m->geom_bodyid[gid];

                        // Only allow selection if this body owns a FREE
                        // joint (teleportable)
                        if (body_free_qpos_adr(mj_c.m, bid) >= 0) {
                            s_selected_body = bid;
                        } else {
                            // not movable by teleport → clear selection
                            s_selected_body = -1;
                            // (optional) ImGui::SetTooltip("Body has no
                            // free joint (not teleportable).");
                        }
                    } else {
                        s_selected_body = -1;
                    }
                }
            }

            if (cam_changed) {
                mjv_updateScene(mj_c.m, mj_c.d, &mj_c.opt, nullptr, &mj_c.cam,
                                mjCAT_ALL, &mj_c.scn);
            }

            ImGui::EndChild();
            ImGui::PopStyleVar(2);
            ImGui::End();
        }

        {
            if (ImGui::Begin("Robot Control", NULL, ImGuiWindowFlags_MenuBar)) {

                if (ImGui::BeginMenuBar()) {
                    if (ImGui::BeginMenu("Tools")) {
                        if (ImGui::MenuItem("Curr Batch Converter")) {
                            show_batch_converter = true;
                        }

                        ImGui::EndMenu();
                    }
                    ImGui::EndMenuBar();
                }

                ImGui::Text("Application average %.3f ms/frame (%.1f FPS)",
                            1000.0f / ImGui::GetIO().Framerate,
                            ImGui::GetIO().Framerate);
            }

            if (orange_connection != nullptr) {
                if (orange_connection->state == ENET_PEER_STATE_CONNECTED) {
                    orange_connected = true;
                } else {
                    orange_connected = false;
                }
            }

            if (shelter_context.peer != nullptr) {
                if (shelter_context.peer->state == ENET_PEER_STATE_CONNECTED) {
                    shelter_context.network_on = true;
                } else {
                    shelter_context.network_on = false;
                }
            }

            if (ImGui::Button(orange_connected ? "Disconnect Orange"
                                               : "Connect to Orange")) {
                if (orange_connected) {
                    enet_peer_disconnect(orange_connection, 0);
                } else {
                    orange_connection =
                        connect_peer(&client, 127, 0, 0, 1, 3333);
                }
            }

            ImGui::SameLine();

            if (ImGui::Button(shelter_context.network_on
                                  ? "Disconnect Shelter"
                                  : "Connect to Shelter")) {
                if (shelter_context.network_on) {
                    enet_peer_disconnect(shelter_context.peer, 0);
                } else {
                    shelter_context.peer =
                        connect_peer(&client, 192, 168, 25, 40, 7777);
                }
            }

            ImGui::SameLine();

            if (ImGui::Button(joystick_state->is_enabled
                                  ? "Disable Joystick"
                                  : "Connect to Joystick")) {
                if (joystick_state->is_enabled) {
                    joystick_state->is_enabled = false;
                } else {
                    if (joystick_state->is_connected) {
                        poll_joystick(joystick_state);
                        joystick_state->evt_queued = false;
                        joystick_state->btn_id = JS_BTN_NULL;
                        joystick_state->is_enabled = true;
                    } else {
                        init_joystick(joystick_state);
                        joystick_state->show_button_events = false;
                        joystick_state->is_enabled = true;
                    }
                }
            }

            if (ImGui::BeginTable("Apps", 2,
                                  ImGuiTableFlags_Resizable |
                                      ImGuiTableFlags_NoSavedSettings |
                                      ImGuiTableFlags_Borders)) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::Text("Orange");
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(orange_connected ? "Connected"
                                                        : "Not connected");

                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::Text("Shelter");
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(
                    shelter_context.network_on ? "Connected" : "Not connected");

                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::Text("Joysticks");
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(
                    joystick_state->is_enabled ? "Connected" : "Not connected");

                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::Text("Calibration");
                ImGui::TableNextColumn();
                ImGui::Text("%s", enum_names_calib_state()[calib_state]);

                ImGui::EndTable();
            }

            ImGui::Checkbox("Debug Window",
                            &show_debug_window); // Edit bools storing our
                                                 // window open/close state
            ImGui::End();
        }

        // poll joystick
        if (joystick_state->is_connected && joystick_state->is_enabled) {
            poll_joystick(joystick_state);
        }

        {
            ImGui::Begin("Jogging");

            bool in_jog_mode =
                (robot_rig->robots[0].control_state.mode == JogMode);

            if (!robot_activate) {
                if (ImGui::Button("Start Jogging")) {
                    robot_activate = true;

                    // --- Initialize per-robot UI state ---

                    // Atomics: store initial values (no resize)
                    for (u32 i = 0; i < robot_rig->num_robots; ++i) {
                        g_ui_mode[i].store(UIMode::Jog,
                                           std::memory_order_release);
                        g_servo_hold[i].store(false, std::memory_order_release);
                        g_servo_kind_idx[i].store((int)ServoKind::SpeedL,
                                                  std::memory_order_release);
                        g_ik_request[i].store(false, std::memory_order_relaxed);
                        g_ik_status[i].store(IKStatus::Idle,
                                             std::memory_order_relaxed);
                    }

                    // Servo targets can be a vector (movable type)
                    // Resize g_servo_target for however many robots are active
                    g_servo_target.resize(robot_rig->num_robots);
                    g_servo_target_q.resize(robot_rig->num_robots);

                    // Copy each robot's default target pose from
                    // above_arena_tcp
                    double above_arena_tcp[3][6] = {
                        {-0.1200, -0.6039, 0.4552, 0.0293, -3.1394, 0.0005},
                        {-0.1200, -0.6039, 0.4552, 0.0293, -3.1394, 0.0005},
                        {0.0864, -0.5978, 0.4372, 0.0389, 3.1413, -0.00007}};

                    for (u32 i = 0; i < robot_rig->num_robots; ++i) {
                        for (int j = 0; j < 6; ++j) {
                            g_servo_target[i][j] = above_arena_tcp[i][j];
                        }
                    }

                    double above_arena_j[3][6] = {
                        {-1.4784, -1.4068, -1.6802, -1.6254, 1.5698, 0.0731},
                        {-1.4784, -1.4068, -1.6802, -1.6254, 1.5698, 0.0731},
                        {1.4221, -1.7557, 1.7293, -1.5435, -1.5725, -0.1246}};

                    for (u32 i = 0; i < robot_rig->num_robots; ++i) {
                        for (int j = 0; j < 6; ++j) {
                            g_servo_target_q[i][j] = above_arena_j[i][j];
                        }
                    }

                    // --- Spin up robot threads (unchanged logic) ---
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        r.control_state.activate = true;
                        r.control_state.mode =
                            JogMode; // you keep using JogMode here
                        r.queue = new TSQueue<ThreadMessage>;

                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;

                        r.thread = new std::thread(
                            &robot_jog, robot_rig, i,
                            &joint_position_all[joint_start_pos],
                            &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }
                }
            } else if (in_jog_mode) {
                if (ImGui::Button("Stop Jogging")) {
                    // signal threads to exit
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        r.control_state.activate = false;
                    }
                    // join and clean up
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        if (r.thread && r.thread->joinable()) {
                            r.thread->join();
                            delete r.thread;
                            r.thread = nullptr;
                        }
                        delete r.queue;
                        r.queue = nullptr;
                    }
                    robot_activate = false;
                }
            }

            bool jog_ready = robot_activate && in_jog_mode;
            ImGui::BeginDisabled(!jog_ready);

            int selected = g_selected_robot.load(std::memory_order_relaxed);
            const char *items[] = {"Robot 0", "Robot 1", "Robot 2"};
            if (ImGui::Combo("Jog Robot", &selected, items,
                             IM_ARRAYSIZE(items))) {
                g_selected_robot.store(selected, std::memory_order_release);
            }

            // -------------------- Jog buttons (unchanged)
            // --------------------
            //
            // --- Jog buttons ---
            if (ImGui::Button(ICON_FK_ARROW_UP, ImVec2(40, 40))) {
            }
            bool up_held = ImGui::IsItemActive();

            ImGui::SameLine();
            if (ImGui::Button(ICON_FK_ARROW_DOWN, ImVec2(40, 40))) {
            }
            bool down_held = ImGui::IsItemActive();

            ImGui::SameLine();
            if (ImGui::Button(ICON_FK_ARROW_LEFT, ImVec2(40, 40))) {
            }
            bool left_held = ImGui::IsItemActive();

            ImGui::SameLine();
            if (ImGui::Button(ICON_FK_ARROW_RIGHT, ImVec2(40, 40))) {
            }
            bool right_held = ImGui::IsItemActive();

            ImGui::SameLine();
            if (ImGui::Button(ICON_FK_ARROW_CIRCLE_UP, ImVec2(40, 40))) {
            }
            bool forward_held = ImGui::IsItemActive();

            ImGui::SameLine();
            if (ImGui::Button(ICON_FK_ARROW_CIRCLE_DOWN, ImVec2(40, 40))) {
            }
            bool backward_held = ImGui::IsItemActive();

            // Map held button → command
            Cmd c = Cmd::IDLE;
            if (up_held)
                c = Cmd::UP;
            else if (down_held)
                c = Cmd::DOWN;
            else if (left_held)
                c = Cmd::LEFT;
            else if (right_held)
                c = Cmd::RIGHT;
            else if (forward_held)
                c = Cmd::FORWARD;
            else if (backward_held)
                c = Cmd::BACKWARD;

            g_cmd.store(c, std::memory_order_release);

            ImGui::EndDisabled();

            double x = g_actual_tcp[g_selected_robot][0].load(
                std::memory_order_acquire);
            double y = g_actual_tcp[g_selected_robot][1].load(
                std::memory_order_acquire);
            double z = g_actual_tcp[g_selected_robot][2].load(
                std::memory_order_acquire);
            double rx = g_actual_tcp[g_selected_robot][3].load(
                std::memory_order_acquire);
            double ry = g_actual_tcp[g_selected_robot][4].load(
                std::memory_order_acquire);
            double rz = g_actual_tcp[g_selected_robot][5].load(
                std::memory_order_acquire);

            ImGui::Text("Actual TCP:");
            ImGui::Text("xyz  = %.4f  %.4f  %.4f (m)", x, y, z);
            ImGui::Text("rvec = %.4f  %.4f  %.4f (rad)", rx, ry, rz);
            ImGui::Text("angle= %.2f deg",
                        degrees((float)sqrt(rx * rx + ry * ry + rz * rz)));

            // -------------------- NEW: Servo controls
            // ------------------------
            //
            ImGui::SeparatorText("Servo (hold-to-move)");

            bool ready = robot_activate && jog_ready && selected >= 0 &&
                         selected < (int)robot_rig->num_robots &&
                         selected < (int)g_servo_target.size() &&
                         selected < (int)g_servo_target_q.size();

            ImGui::BeginDisabled(!ready);
            if (ready) {
                static const char *kinds[] = {"speedL (Cartesian vel)",
                                              "speedJ (Joint vel)"};
                int kind =
                    g_servo_kind_idx[selected].load(std::memory_order_acquire);
                if (ImGui::Combo("Mode", &kind, kinds, IM_ARRAYSIZE(kinds)))
                    g_servo_kind_idx[selected].store(kind,
                                                     std::memory_order_release);

                auto &tgt = g_servo_target[selected];
                auto &tgtq = g_servo_target_q[selected];

                if (kind == (int)ServoKind::SpeedL) {
                    // Cartesian target (x, y, z)
                    double pos[3] = {tgt[0], tgt[1], tgt[2]};
                    if (ImGui::InputScalarN("Target Pos [m]",
                                            ImGuiDataType_Double, pos, 3,
                                            nullptr, nullptr, "%.6f")) {
                        tgt[0] = pos[0];
                        tgt[1] = pos[1];
                        tgt[2] = pos[2];
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Copy Pos")) {
                        char buf[128];
                        snprintf(buf, sizeof(buf), "%.6f, %.6f, %.6f", tgt[0],
                                 tgt[1], tgt[2]);
                        ImGui::SetClipboardText(buf);
                    }

                    // Orientation target (rx, ry, rz)
                    double rot[3] = {tgt[3], tgt[4], tgt[5]};
                    if (ImGui::InputScalarN("Target Rot [rad]",
                                            ImGuiDataType_Double, rot, 3,
                                            nullptr, nullptr, "%.6f")) {
                        tgt[3] = rot[0];
                        tgt[4] = rot[1];
                        tgt[5] = rot[2];
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Copy Rot")) {
                        char buf[128];
                        snprintf(buf, sizeof(buf), "%.6f, %.6f, %.6f", tgt[3],
                                 tgt[4], tgt[5]);
                        ImGui::SetClipboardText(buf);
                    }
                }

                // Joint target only shown when SpeedJ selected
                if (kind == (int)ServoKind::SpeedJ) {
                    double q[6] = {tgtq[0], tgtq[1], tgtq[2],
                                   tgtq[3], tgtq[4], tgtq[5]};
                    if (ImGui::InputScalarN("Joint Target q [rad]",
                                            ImGuiDataType_Double, q, 6, nullptr,
                                            nullptr, "%.6f")) {
                        for (int i = 0; i < 6; ++i)
                            tgtq[i] = q[i];
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Copy q")) {
                        char buf[256];
                        snprintf(buf, sizeof(buf),
                                 "%.6f, %.6f, %.6f, %.6f, %.6f, %.6f", tgtq[0],
                                 tgtq[1], tgtq[2], tgtq[3], tgtq[4], tgtq[5]);
                        ImGui::SetClipboardText(buf);
                    }
                }

                // Hold-to-move button
                if (ImGui::Button("Hold to Move", ImVec2(140, 36))) {
                }
                bool hold = ImGui::IsItemActive();
                g_servo_hold[selected].store(hold, std::memory_order_release);
                g_ui_mode[selected].store(hold ? UIMode::Servo : UIMode::Jog,
                                          std::memory_order_release);

                ImGui::SeparatorText("Inverse Kinematics");

                ImGui::BeginDisabled(!robot_activate || selected < 0 ||
                                     selected >= (int)robot_rig->num_robots);
                {
                    // Button to request IK conversion
                    if (ImGui::Button("Target TCP to q", ImVec2(160, 0))) {
                        g_ik_status[selected].store(IKStatus::Idle,
                                                    std::memory_order_release);
                        g_ik_request[selected].store(true,
                                                     std::memory_order_release);
                    }

                    // Status indicator
                    ImGui::SameLine();
                    IKStatus st =
                        g_ik_status[selected].load(std::memory_order_acquire);
                    if (st == IKStatus::Ok)
                        ImGui::TextColored(ImVec4(0.2f, 0.8f, 0.2f, 1.0f),
                                           "OK");
                    else if (st == IKStatus::Fail)
                        ImGui::TextColored(ImVec4(0.9f, 0.3f, 0.3f, 1.0f),
                                           "Fail");
                    else
                        ImGui::TextDisabled("waiting...");

                    // (optional) show computed joint vector
                    if (st == IKStatus::Ok) {
                        const auto &q = g_servo_target_q[selected];
                        ImGui::Text(
                            "q [rad]: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f", q[0],
                            q[1], q[2], q[3], q[4], q[5]);

                        ImGui::SameLine();
                        if (ImGui::Button("Copy q##ik")) {
                            char buf[256];
                            snprintf(buf, sizeof(buf),
                                     "%.6f, %.6f, %.6f, %.6f, %.6f, %.6f", q[0],
                                     q[1], q[2], q[3], q[4], q[5]);
                            ImGui::SetClipboardText(buf);
                        }
                    }
                }
                ImGui::EndDisabled();
            }
            ImGui::EndDisabled();

            // -------------------- Gripper (unchanged)
            // ------------------------
            ImGui::SeparatorText("Gripper");
            ImGui::BeginDisabled(!jog_ready);

            if (ImGui::Button("Activate")) {
                g_cmd.store(Cmd::GRIPPER_ACTIVATE, std::memory_order_release);
            }
            ImGui::SameLine();
            if (ImGui::Button("Open")) {
                g_cmd.store(Cmd::GRIPPER_OPEN, std::memory_order_release);
            }
            ImGui::SameLine();
            if (ImGui::Button("Close")) {
                g_cmd.store(Cmd::GRIPPER_CLOSE, std::memory_order_release);
            }

            ImGui::EndDisabled();
            ImGui::End();
        }

        {
            ImGui::Begin("Curriculum");

            ImGui::TextDisabled("Name:");
            ImGui::SameLine();
            ImGui::Text("%s", curriculum->name.c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("Total Trials:");
            ImGui::SameLine();
            ImGui::Text("%zu", curriculum->exp_curr.size());

            if (ImGui::BeginTable("CurriculumRobotTable", 4,
                                  ImGuiTableFlags_Borders |
                                      ImGuiTableFlags_RowBg)) {
                // Header row
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Text(""); // Empty top-left cell
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImVec4(0.9f, 0.75f, 0.45f, 1.0f),
                                   "Bumblebee");

                ImGui::TableSetColumnIndex(2);
                ImGui::TextColored(ImVec4(0.9f, 0.45f, 0.45f, 1.0f), "Optimus");

                ImGui::TableSetColumnIndex(3);
                ImGui::TextColored(ImVec4(0.45f, 0.75f, 0.45f, 1.0f),
                                   "Grimlock");

                // Row 1: Number of Balls
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(ImVec4(0.8f, 0.2f, 1.0f, 1.0f),
                                   "No. of Balls");
                for (int i = 0; i < 3; ++i) {
                    ImGui::TableSetColumnIndex(i + 1);
                    ImGui::Text("%d", curriculum->balls_per_robot[i]);
                }

                // Row 2: Active Obstacles
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(ImVec4(0.8f, 0.2f, 1.0f, 1.0f), "Obstacle");
                for (int i = 0; i < 3; ++i) {
                    ImGui::TableSetColumnIndex(i + 1);
                    ImGui::Text("%s", active_obstcle_to_string(
                                          curriculum->active_obstcle[i]));
                }

                ImGui::EndTable();
            }

            // Flags & sizing (same as yours)
            static ImGuiTableFlags scroll_table_flags =
                ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                ImGuiTableFlags_BordersOuter | ImGuiTableFlags_BordersV |
                ImGuiTableFlags_Resizable | ImGuiTableFlags_Reorderable |
                ImGuiTableFlags_Hideable;

            const float TEXT_BASE_HEIGHT =
                ImGui::GetTextLineHeightWithSpacing();
            ImVec2 outer_size = ImVec2(0.0f, TEXT_BASE_HEIGHT * 8);
            // Track last centered indices so we don't fight user scroll
            static int last_centered_active = -1;
            static int last_centered_selected = -1;

            if (ImGui::BeginTable("TrialSelectionTable", 1, scroll_table_flags,
                                  outer_size)) {
                ImGui::TableSetupColumn("##trial_in_curr",
                                        ImGuiTableColumnFlags_None);

                const int total = static_cast<int>(curriculum->exp_curr.size());
                const bool session_running =
                    (curriculum->session_state == SessionRunning);

                const int active_i =
                    (session_running && total > 0)
                        ? std::clamp(curriculum->which_trial, 0, total - 1)
                        : -1;

                // valid selected index (or -1 if none)
                int selected_i =
                    (total > 0) ? std::clamp(selected_trial, 0, total - 1) : -1;

                // Choose what to center: active wins, otherwise selected
                const bool want_center_active =
                    (active_i != -1 && active_i != last_centered_active);
                const bool want_center_selected =
                    (active_i == -1 && selected_i != -1 &&
                     selected_i != last_centered_selected);

                const int target_i = want_center_active     ? active_i
                                     : want_center_selected ? selected_i
                                                            : -1;

                ImGuiListClipper clipper;
                clipper.Begin(total, TEXT_BASE_HEIGHT);

                // Ensure our target row is processed this frame even if clipped
                if (target_i != -1) {
                    clipper.IncludeItemByIndex(target_i);
                }

                while (clipper.Step()) {
                    for (int i = clipper.DisplayStart; i < clipper.DisplayEnd;
                         ++i) {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);

                        const bool is_active = (i == active_i);

                        if (is_active) {
                            ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0,
                                                   IM_COL32(60, 0, 90, 64));
                            ImGui::PushStyleColor(
                                ImGuiCol_Text,
                                ImVec4(0.85f, 0.35f, 1.0f, 1.0f));
                        }

                        // Center whichever row we targeted (active or selected)
                        if (i == target_i) {
                            ImGui::SetScrollHereY(0.5f);
                            if (want_center_active)
                                last_centered_active = active_i;
                            if (want_center_selected)
                                last_centered_selected = selected_i;
                        }

                        std::string label = std::to_string(i) + ": " +
                                            curriculum->exp_curr[i].name;

                        if (ImGui::Selectable(
                                label.c_str(), selected_trial == i,
                                ImGuiSelectableFlags_SpanAllColumns)) {
                            selected_trial = i;
                            selected_i = i; // keep local in sync

                            trial_name =
                                curriculum->exp_curr[selected_trial].name;
                            interactive_trial =
                                curriculum->exp_curr[selected_trial];

                            trial_update_mj_objects(robot_rig,
                                                    &interactive_trial, &mj_c);

                            // Optional: if session isn't running, you can
                            // center immediately on click. This will still only
                            // happen once because of last_centered_selected. if
                            // (active_i == -1) { last_centered_selected = -1; }
                            // // uncomment if you want force recenter on click
                        }

                        if (is_active) {
                            ImGui::PopStyleColor();
                        }
                    }
                }

                ImGui::EndTable();
            }

            if (ImGui::IsKeyPressed(ImGuiKey_LeftBracket, true)) {
                if (selected_trial > 0) {
                    selected_trial--;
                    trial_update_mj_objects(
                        robot_rig, &curriculum->exp_curr[selected_trial],
                        &mj_c);
                    interactive_trial = curriculum->exp_curr[selected_trial];
                }
            };

            if (ImGui::IsKeyPressed(ImGuiKey_RightBracket, true)) {
                if (selected_trial < (curriculum->exp_curr.size() - 1)) {
                    selected_trial++;
                    trial_update_mj_objects(
                        robot_rig, &curriculum->exp_curr[selected_trial],
                        &mj_c);
                    interactive_trial = curriculum->exp_curr[selected_trial];
                }
            };

            if (ImGui::Button("Initial Position")) {
                intialize_mujoco_objects(robot_rig, mj_c,
                                         curriculum->active_obstcle);
            }

            if (ImGui::Button("Save")) {
                // Build the suggested filename, same as your old logic
                std::string suggestedName;
                if (curriculum->name.empty()) {
                    char temp_string[64] = {0};
                    current_date_time(temp_string);
                    suggestedName = std::string(temp_string) + ".bin";
                } else {
                    suggestedName = curriculum->name + ".bin";
                }

                // Configure the dialog
                IGFD::FileDialogConfig config;
                config.path =
                    indigo_root_dir_str + "/curriculum"; // starting folder
                config.fileName = suggestedName;         // prefill name
                config.countSelectionMax = 1;
                config.flags =
                    ImGuiFileDialogFlags_ConfirmOverwrite; // warn on
                                                           // overwrite

                // Filter examples:
                //  - simple: "*.bin"
                //  - collections (depending on your ImGuiFileDialog
                //  version):
                //    "Binary file{.bin},All files{.*}"
                ImGuiFileDialog::Instance()->OpenDialog(
                    "SaveCurriculumDlg", "Save Curriculum",
                    "Binary file{.bin},All files{.*}", config);
            }

            if (ImGui::Button("Load")) {
                IGFD::FileDialogConfig config;
                config.countSelectionMax = 1;
                config.path = indigo_root_dir_str + "/curriculum";
                config.flags = ImGuiFileDialogFlags_Modal;
                ImGuiFileDialog::Instance()->OpenDialog(
                    "LoadCurr", "Load Curriculum", ".bin", config);
            }
            ImGui::Checkbox("Merge", &merge_load);
            ImGui::SameLine();
            ImGui::Checkbox("No Long Obstacle", &curr_disable_lo);
            ImGui::SameLine();
            ImGui::Checkbox("Old Format", &curr_old_format);
            if (curr_old_format) {
                ImGui::SameLine();
                ImGui::Checkbox("Obstacle is Container",
                                &obstacle_is_container);
            }

            ImGui::End();
        }

        // Input directory
        if (show_batch_converter) {
            if (ImGui::Begin("Curr Batch Converter", &show_batch_converter,
                             ImGuiWindowFlags_None)) {

                ImGui::Text("Curriculum Input Folder:");
                ImGui::SameLine();
                ImGui::TextDisabled("%s", batch_convert_input_dir.c_str());

                ImGui::SameLine();
                if (ImGui::Button("Browse##InputDir")) {
                    IGFD::FileDialogConfig config;
                    config.countSelectionMax = 1;
                    config.path = batch_convert_input_dir;
                    ImGuiFileDialog::Instance()->OpenDialog(
                        "ChooseBatchInputDir", "Choose Input Directory",
                        nullptr, config);
                }

                // Output directory
                ImGui::Text("Curriculum Output Folder:");
                ImGui::SameLine();
                ImGui::TextDisabled("%s", batch_convert_output_dir.c_str());

                ImGui::SameLine();
                if (ImGui::Button("Browse##OutputDir")) {
                    IGFD::FileDialogConfig config;
                    config.countSelectionMax = 1;
                    config.path = batch_convert_output_dir;
                    ImGuiFileDialog::Instance()->OpenDialog(
                        "ChooseBatchOutputDir", "Choose Output Directory",
                        nullptr, config);
                }

                ImGui::Checkbox("No Long Obstacle", &curr_disable_lo);
                ImGui::SameLine();
                ImGui::Checkbox("Old Format", &curr_old_format);
                if (curr_old_format) {
                    ImGui::SameLine();
                    ImGui::Checkbox("Obstacle is Container",
                                    &obstacle_is_container);
                }

                if (ImGui::Button("Convert")) {
                    std::vector<std::filesystem::path> curr_files =
                        scan_bin_files(batch_convert_input_dir);
                    for (const std::filesystem::path &input_path : curr_files) {
                        std::string curr_name = input_path.filename().string();
                        std::filesystem::path full_input_path =
                            std::filesystem::path(batch_convert_input_dir) /
                            curr_name;
                        if (curr_old_format) {
                            load_curriculum_v0(curriculum,
                                               full_input_path.string(), false,
                                               obstacle_is_container);
                        } else {
                            load_curriculum(curriculum,
                                            full_input_path.string(), false,
                                            curr_disable_lo);
                        }
                        std::filesystem::path output_path =
                            std::filesystem::path(batch_convert_output_dir) /
                            curr_name;
                        save_curriculum(curriculum, output_path.string());
                    }
                }
                ImGui::End();
            }
        }

        if (ImGuiFileDialog::Instance()->Display("ChooseBatchInputDir")) {
            if (ImGuiFileDialog::Instance()->IsOk()) {
                batch_convert_input_dir =
                    ImGuiFileDialog::Instance()->GetCurrentPath();
            }
            ImGuiFileDialog::Instance()->Close();
        }

        if (ImGuiFileDialog::Instance()->Display("ChooseBatchOutputDir")) {
            if (ImGuiFileDialog::Instance()->IsOk()) {
                batch_convert_output_dir =
                    ImGuiFileDialog::Instance()->GetCurrentPath();
            }
            ImGuiFileDialog::Instance()->Close();
        }

        if (ImGuiFileDialog::Instance()->Display("LoadCurr")) {
            if (ImGuiFileDialog::Instance()->IsOk()) {
                auto selected_file =
                    ImGuiFileDialog::Instance()->GetSelection();
                std::string curr_name = selected_file.begin()->second;
                if (curr_old_format) {
                    load_curriculum_v0(curriculum, curr_name, merge_load,
                                       obstacle_is_container);
                } else {
                    load_curriculum(curriculum, curr_name, merge_load,
                                    curr_disable_lo);
                }
                intialize_mujoco_objects(robot_rig, mj_c,
                                         curriculum->active_obstcle);
            }
            // close
            ImGuiFileDialog::Instance()->Close();
        }

        // Draw the dialog each frame
        if (ImGuiFileDialog::Instance()->Display("SaveCurriculumDlg")) {
            if (ImGuiFileDialog::Instance()->IsOk()) {
                // Full path the user chose (may contain or omit extension)
                std::string outPath =
                    ImGuiFileDialog::Instance()->GetFilePathName();

                // Append .bin if missing
                auto has_bin_ext = [](const std::string &s) {
                    auto pos = s.find_last_of('.');
                    if (pos == std::string::npos)
                        return false;
                    std::string ext = s.substr(pos);
                    for (auto &c : ext)
                        c = (char)tolower(c);
                    return (ext == ".bin");
                };
                if (!has_bin_ext(outPath)) {
                    outPath += ".bin";
                }

                save_curriculum(curriculum, outPath);

                std::string file_name;
                {
                    // Remove directory part
                    auto slash = outPath.find_last_of("/\\");
                    std::string fname = (slash == std::string::npos)
                                            ? outPath
                                            : outPath.substr(slash + 1);
                    // Remove extension
                    auto dot = fname.find_last_of('.');
                    file_name = (dot == std::string::npos)
                                    ? fname
                                    : fname.substr(0, dot);
                }
                curriculum->name = file_name;
            }
            ImGuiFileDialog::Instance()->Close();
        }

        // parameters
        draw_parameters_gui(interactive_trial, robot_rig, mj_c, curriculum,
                            selected_trial, trial_name);

        if (orange_connection != nullptr) {
            if (calib_state == CalibPoseReached) {
                send_reply_for_last_cmd(builder, orange_connection,
                                        &g_last_command, true, 0, "ok");
                calib_state = CalibWaitNext;
            } else if (calib_state == CalibDone) {
                send_reply_for_last_cmd(builder, orange_connection,
                                        &g_last_command, true, 0, "done");
                calib_state = CalibIdle;
            }
        }

        // if (orange_connection != nullptr) {
        //     if (calib_state == CalibPoseReached) {
        //         indigo_send_message(
        //             &client, &builder, orange_connection,
        //             FetchGame::SignalType_CalibrationPoseReached);
        //         calib_state = CalibWaitNext;
        //     } else if (calib_state == CalibDone) {
        //         indigo_send_message(&client, &builder,
        //         orange_connection,
        //                             FetchGame::SignalType_CalibrationDone);
        //         calib_state = CalibIdle;
        //     }
        // }

        {
            ImGui::Begin("Experiment");

            if (ImGui::Checkbox("Robot Offline", &robot_offline)) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    robot_rig->robots[i].control_state.offline_mode =
                        robot_offline;
                }
            }
            ImGui::SameLine();
            ImGui::Checkbox("Shelter Offline", &shelter_context.offline);

            if (ImGui::Button("PowerOn")) {
                std::vector<std::thread> threads;

                // Launch 3 threads directly using the function pointer
                threads.emplace_back(&robot_power_on, robot_rig, 0);
                threads.emplace_back(&robot_power_on, robot_rig, 1);
                threads.emplace_back(&robot_power_on, robot_rig, 2);

                // Wait for all to finish
                for (auto &t : threads) {
                    if (t.joinable())
                        t.join();
                }
            }
            ImGui::SameLine();

            if (ImGui::Button("PowerOFF")) {
                if (robot_activate) {
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        if (robot_rig->robots[i].control_state.activate) {
                            robot_rig->robots[i].control_state.activate = false;
                            robot_rig->robots[i].thread->join();
                        }
                    }
                }
                std::vector<std::thread> threads;

                // Launch 3 threads directly using the function pointer
                threads.emplace_back(&robot_power_off, robot_rig, 0);
                threads.emplace_back(&robot_power_off, robot_rig, 1);
                threads.emplace_back(&robot_power_off, robot_rig, 2);

                // Wait for all to finish
                for (auto &t : threads) {
                    if (t.joinable())
                        t.join();
                }
            }

            if (ImGui::Button(robot_activate ? "Deactivate Hardware"
                                             : "Activate Hardware")) {

                robot_activate = !robot_activate;
                if (robot_activate) {
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        robot_rig->robots[i].control_state.activate = true;
                        robot_rig->robots[i].control_state.mode = RemoteMode;
                        robot_rig->robots[i].queue = new TSQueue<ThreadMessage>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;
                        robot_rig->robots[i].thread = new std::thread(
                            &robot_work, robot_rig, i,
                            &joint_position_all[joint_start_pos],
                            &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }

                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        ThreadMessage action;
                        action = {GoHome, NULL};
                        robot_rig->robots[i].queue->push(action);
                        action = {OpenGripper, NULL};
                        robot_rig->robots[i].queue->push(action);
                    }

                    if (!shelter_context.offline) {
                        if (!shelter_context.network_on) {
                            shelter_context.peer =
                                connect_peer(&client, 192, 168, 25, 40, 7777);
                            std::cout << shelter_context.peer << std::endl;
                            if (shelter_context.peer) {
                                shelter_context.network_on = true;
                            }
                        }
                    }

                    if (orange_connection != nullptr) {
                        if (orange_connection->state ==
                            ENET_PEER_STATE_CONNECTED) {
                            orange_connected = true;
                        }
                    }

                    if (!orange_connected) {
                        orange_connection =
                            connect_peer(&client, 127, 0, 0, 1, 3333);
                    }
                } else {
                    // signal threads to exit
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        r.control_state.activate = false;
                    }
                    // join and clean up
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        if (r.thread && r.thread->joinable()) {
                            r.thread->join();
                            delete r.thread;
                            r.thread = nullptr;
                        }
                        delete r.queue;
                        r.queue = nullptr;
                    }
                    robot_activate = false;
                }
            }

            if (ImGui::Button("Stop All Robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].control_state.activate) {
                        robot_rig->robots[i].control_state.stop = true;
                        ThreadMessage action;
                        action = {StopJ, NULL};
                        robot_rig->robots[i].queue->push(action);
                    }
                }
            }

            ImGui::SameLine();

            if (ImGui::Button("Start All Robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].control_state.activate) {
                        robot_rig->robots[i].control_state.stop = false;
                    }
                }
            }

            if (robot_activate) {
                bool all_remote = true;
                for (int i = 0; i < 3; ++i) {
                    if (robot_rig->robots[i].control_state.mode != RemoteMode) {
                        all_remote = false;
                        break;
                    }
                }
                if (all_remote) {
                    ramp_obstacle_task_gui(curriculum, robot_rig,
                                           shelter_context, my_logger, &mj_c,
                                           joystick_state);
                }
            }
            ImGui::End();
        }

        if (shelter_context.network_on) {

            {
                ImGui::Begin("Simpleshelter");
                static bool with_sound_100 = false;
                static bool with_sound_50 = false;
                bool invalid_Y_press =
                    (curriculum->curr_mode != SingleBallTrain &&
                     joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_Y);

                if (invalid_Y_press) {
                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }

                if (ImGui::Button("Test Reward 100ul") ||
                    (joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_A)) {
                    my_logger->info("Test Reward 100ul");
                    ENetPacket *packet = enet_packet_create(
                        "dispense;r1;100\n", strlen("dispense;r1;100\n") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);

                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }

                if (ImGui::Button("Reward 100ul") ||
                    (joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_A)) {
                    curriculum->acc_reward += 0.1;
                    my_logger->info("Reward 100ul");
                    ENetPacket *packet = enet_packet_create(
                        "dispense;r1;100\n", strlen("dispense;r1;100\n") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);

                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;

                    if (with_sound_100) {
                        my_logger->info("sound cue");
                        ENetPacket *packet =
                            enet_packet_create("sound", strlen("sound") + 1,
                                               ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }
                ImGui::SameLine();
                ImGui::Checkbox("with sound##100ul", &with_sound_100);

                if (ImGui::Button("Reward 50ul")) {
                    curriculum->acc_reward += 0.05;
                    my_logger->info("Reward 50ul");
                    ENetPacket *packet = enet_packet_create(
                        "dispense;r1;50\n", strlen("dispense;r1;50\n") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                    if (with_sound_50) {
                        my_logger->info("sound cue");
                        ENetPacket *packet =
                            enet_packet_create("sound", strlen("sound") + 1,
                                               ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }
                ImGui::SameLine();
                ImGui::Checkbox("with sound##50ul", &with_sound_50);

                if (ImGui::Button("Sound") ||
                    (joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_RB)) {
                    my_logger->info("sound cue");
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);

                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }

                if (ImGui::Button(shelter_context.entry_open ? "Close Door"
                                                             : "Open Door") ||
                    (joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_X)) {
                    if (shelter_context.entry_open) {
                        ENetPacket *packet = enet_packet_create(
                            "Close Door", strlen("Close Door") + 1,
                            ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    } else {
                        ENetPacket *packet = enet_packet_create(
                            "Open Door", strlen("Open Door") + 1,
                            ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                    shelter_context.entry_open = !shelter_context.entry_open;

                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }

                if (ImGui::Button("Ball Door Toggle") ||
                    (joystick_state->evt_queued &&
                     joystick_state->btn_id == JS_BTN_B)) {
                    ENetPacket *packet = enet_packet_create(
                        "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);

                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }

                if (ImGui::Button("Restart Motors")) {
                    ENetPacket *packet = enet_packet_create(
                        "Restart Motors", strlen("Restart Motors") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

                ImGui::End();
            }
        }

        // if (robot_rig->robots[0].control_state.activate) {
        //     if (joystick_state->evt_queued && joystick_state->btn_id
        //     == JS_BTN_LB)
        //     {
        //         ThreadMessage action;
        //         action = {CloseGripper, NULL};
        //         robot_rig->robots[0].queue->push(action);

        //         joystick_state->evt_queued = false;
        //         joystick_state->btn_id = JS_BTN_NULL;
        //     }
        // }

        // if (robot_rig->robots[2].control_state.activate) {
        //     if (joystick_state->evt_queued && joystick_state->btn_id
        //     == JS_BTN_Y)
        //     {
        //         ThreadMessage action;
        //         action = {CloseGripper, NULL};
        //         robot_rig->robots[2].queue->push(action);

        //         joystick_state->evt_queued = false;
        //         joystick_state->btn_id = JS_BTN_NULL;
        //     }
        // }

        if (show_debug_window) {
            for (int i = 0; i < robot_rig->num_robots; i++) {
                ImGui::Begin(robot_rig->robots[i].name.c_str());

                ImGui::Checkbox(
                    "Offline",
                    &robot_rig->robots[i].control_state.offline_mode);
                if (ImGui::Button(robot_rig->robots[i].control_state.activate
                                      ? "Deactivate"
                                      : "Activate")) {
                    robot_rig->robots[i].control_state.activate =
                        !robot_rig->robots[i].control_state.activate;
                    if (robot_rig->robots[i].control_state.activate) {
                        robot_rig->robots[i].queue = new TSQueue<ThreadMessage>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;
                        robot_rig->robots[i].thread = new std::thread(
                            &robot_work, robot_rig, i,
                            &joint_position_all[joint_start_pos],
                            &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    } else {
                        robot_rig->robots[i].thread->join();
                    }
                }

                if (ImGui::Button("Robot Jnts")) {
                    u32 joint_start_pos = i * 7;
                    for (int j = 0; j < 6; j++) {
                        std::cout << joint_position_all[joint_start_pos + j]
                                  << " ";
                    }
                    std::cout << std::endl;
                }

                if (robot_rig->robots[i].control_state.mode == RemoteMode) {
                    if (ImGui::Button("Start teaching")) {
                        ThreadMessage action;
                        action = {StartTeachMode, NULL};
                        robot_rig->robots[i].queue->push(action);
                    }
                }

                if (robot_rig->robots[i].control_state.mode == TeachMode) {
                    if (ImGui::Button("Stop teaching")) {
                        ThreadMessage action;
                        action = {EndTeachMode, NULL};
                        robot_rig->robots[i].queue->push(action);
                    }
                }

                if (ImGui::Button("Open gripper")) {
                    ThreadMessage action;
                    action = {OpenGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Close gripper")) {
                    ThreadMessage action;
                    action = {CloseGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Go home")) {
                    ThreadMessage action;
                    action = {GoHome, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Go above arena")) {
                    ThreadMessage action;
                    action = {GoAboveArena, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab ball")) {
                    ThreadMessage action;
                    action = {GrabBall, &robot_rig->balls[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Give ball")) {
                    // hard coded stateless ball dropping locations
                    RigidObject *balls = robot_rig->balls;

                    Trial one_trial;
                    one_trial.ramps[0] = {OFFARENA};
                    one_trial.ramps[1] = {OFFARENA};
                    one_trial.ramps[2] = {OFFARENA};
                    one_trial.containers[0] = {OFFARENA};
                    one_trial.containers[1] = {OFFARENA};
                    one_trial.containers[2] = {OFFARENA};
                    one_trial.balls[0] = {ONARENA, {0, -309, 180}};
                    one_trial.balls[1] = {ONARENA, {-309, 0, 180}};
                    one_trial.balls[2] = {ONARENA, {0, 309, 180}};

                    set_next_ball_tcp(&balls[i], &one_trial.balls[i],
                                      &robot_rig->robots[i]);

                    ThreadMessage action;
                    action = {GiveBall, &balls[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Drop ball")) {
                    // hard coded stateless ball dropping locations
                    RigidObject *balls = robot_rig->balls;

                    Trial one_trial;
                    one_trial.ramps[0] = {OFFARENA};
                    one_trial.ramps[1] = {OFFARENA};
                    one_trial.ramps[2] = {OFFARENA};
                    one_trial.containers[0] = {OFFARENA};
                    one_trial.containers[1] = {OFFARENA};
                    one_trial.containers[2] = {OFFARENA};
                    one_trial.balls[0] = {ONARENA, {0, -309, 180}};
                    one_trial.balls[1] = {ONARENA, {-309, 0, 180}};
                    one_trial.balls[2] = {ONARENA, {0, 309, 180}};

                    set_next_ball_tcp(&balls[i], &one_trial.balls[i],
                                      &robot_rig->robots[i]);

                    ThreadMessage action;
                    action = {DropBall, &balls[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab ramp floor")) {
                    ThreadMessage action;
                    action = {GrabObjectFloor, &robot_rig->ramps[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab container floor")) {
                    ThreadMessage action;
                    action = {GrabObjectFloor, &robot_rig->containers[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (orange_connected && calib_state == CalibIdle &&
                    ImGui::Button("Camera calibration")) {
                    ThreadMessage action;
                    action = {CameraCalibration, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab ball calib")) {
                    ThreadMessage action;
                    action = {GrabBallCalib, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (calib_state != CalibIdle &&
                    ImGui::Button("Robot calibration")) {
                    ThreadMessage action;
                    action = {BallMovement, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Calibration next pose")) {
                    calib_state = CalibNextPose;
                }

                if (ImGui::Button("Calibration abort")) {
                    calib_state = CalibAbort;
                }

                // if (ImGui::Button("Place ramp at"))
                // {
                //     ThreadMessage action;
                //     action = {PlaceObjectAt, &robot_rig->ramps[i]};
                //     robot_rig->robots[i].queue->push(action);
                // }

                // if (ImGui::Button("Place obstacle at"))
                // {
                //     ThreadMessage action;
                //     action = {PlaceObjectAt,
                //     &robot_rig->obstacles[i]};
                //     robot_rig->robots[i].queue->push(action);
                // }

                // if (ImGui::Button("Place ball ramp"))
                // {
                //     ThreadMessage action;
                //     action = {PlaceBallRamp, &robot_rig->balls[i]};
                //     robot_rig->robots[i].queue->push(action);
                // }

                // if (ImGui::Button("Put ramp floor"))
                // {
                //     ThreadMessage action;
                //     action = {PutObjectFloor, &robot_rig->ramps[i]};
                //     robot_rig->robots[i].queue->push(action);
                // }

                if (ImGui::Button("Get pose")) {
                    ThreadMessage action;
                    action = {GetPose, nullptr};
                    robot_rig->robots[i].queue->push(action);
                }

                ImGui::End();
            }
        }

        render_a_frame(window);
        my_logger->flush();
    }

    my_logger->info("exit");
    my_logger->flush();

    if (curriculum->session_state == SessionRunning) {
        curriculum->session_state = SessionIdle;
        curriculum->thread->join();
    }

    for (u32 i = 0; i < robot_rig->num_robots; i++) {
        if (robot_rig->robots[i].control_state.activate) {
            robot_rig->robots[i].control_state.activate = false;
            robot_rig->robots[i].thread->join();
        }
    }

    quit_enet = true;
    enet_thread.join();

    enet_release(&client);
    deinitialize_mujoco(&mj_c);
    gx_cleanup(window);
    return 0;
}
