#include "robot_base.h"
#define ENET_IMPLEMENTATION
#include "FrameBuffer.h"
#include "IconsForkAwesome.h"
#include "ctrl_generated.h"
#include "curr_utils.h"
#include "global.h"
#include "gx_helper.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "js_helper.h"
#include "math.h"
#include "mujoco_helper.h"
#include "network.h"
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

    std::string curr_name;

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
    load_robot_configs(robot_rig, "config/2c349_robots2");

    Curriculum *curriculum = new Curriculum;
    generate_container_task(curriculum);

    bool show_debug_window = false;
    bool robot_activate = false;
    bool robot_offline = false;
    bool merge_load = false;

    flatbuffers::FlatBufferBuilder builder(1024);
    Trial interactive_trial;

    int selected_trial = -1;

    char *prefix_buf = (char *)malloc(64);
    strcpy(prefix_buf, "");
    char *trial_name = (char *)malloc(64);
    strcpy(trial_name, "");
    char *temp_string = (char *)malloc(64);

    mj_context mj_c;
    initialize_mujoco_data(&mj_c,
                           "mujoco_rig_twin/assets/2c349/full_scene.xml");

    set_mujoco_scene(&mj_c);
    set_mujoco_camera(&mj_c);
    mjcb_control = my_controller;

    initialize_default_scene_objects(robot_rig, &mj_c);
    bool orange_connected = false;

    ImGuiIO &io = ImGui::GetIO();
    (void)io;
    f32 last_time = tick();
    f32 current_time = tick();
    my_logger->info("init");

    bool curr_old_format = false;
    CamCmd g_last_command;

    while (!glfwWindowShouldClose(window->render_target)) {
        // networking
        current_time = tick();
        // Handle All Incoming Packets and Send any enqued packets, does this
        // need to be on another thread?
        service_network(
            &client, current_time - last_time, [&](const ENetEvent &evnt) {
                switch (evnt.type) {
                // New connection request or an existing peer accepted our
                // connection request
                case ENET_EVENT_TYPE_CONNECT: {
                    if (evnt.peer == orange_connection) {
                        printf("Network: Successfully connected to Orange! \n");
                        send_bringup_message(builder, orange_connection);
                    }
                    if (evnt.peer == shelter_context.peer) {
                        printf("Network: Successfully connected to "
                               "SimpleShelter! \n");
                    }
                } break;

                // Server has sent us a new packet
                case ENET_EVENT_TYPE_RECEIVE: {
                    // std::cout << " A packet was received" << std::endl;

                    std::vector<uint8_t> data_bytes;
                    data_bytes.assign(evnt.packet->data,
                                      evnt.packet->data +
                                          evnt.packet->dataLength);

                    const camnet::v1::Server *cmd = nullptr;
                    if (!parse_server(data_bytes, cmd))
                        break;
                    if (!cmd || cmd->kind() != camnet::v1::Kind_KindCommand)
                        break;
                    auto ctrl = cmd->control();

                    g_last_command.ctrl = ctrl;
                    g_last_command.job_id = cmd->job_id()->str();
                    g_last_command.epoch = cmd->epoch();
                    g_last_command.seq = cmd->seq();

                    switch (ctrl) {
                    case camnet::v1::ServerControl_OPENCAMERA:
                    case camnet::v1::ServerControl_STARTRECORDING:
                    case camnet::v1::ServerControl_STARTSTREAMING:
                    case camnet::v1::ServerControl_STOPRECORDING:
                    case camnet::v1::ServerControl_STARTTHREAD:
                    case camnet::v1::ServerControl_TAKEPICTURE:
                        send_phase_reply(builder, orange_connection, cmd);
                        break;

                    case camnet::v1::ServerControl_BUMBLEBEEBOARD: {
                        ThreadMessage action;
                        action = {CameraCalibration, NULL};
                        robot_rig->robots[0].queue->push(action);
                        break;
                    }

                    case camnet::v1::ServerControl_NEXTPOSE: {
                        std::cout << "next pose" << std::endl;
                        calib_state = CalibNextPose;
                        break;
                    }

                    case camnet::v1::ServerControl_GRIMLOCKBOARD: {
                        ThreadMessage action;
                        action = {CameraCalibration, NULL};
                        robot_rig->robots[2].queue->push(action);
                        break;
                    }

                    case camnet::v1::ServerControl_TRIALTRIGGER: {
                        // std::cout << "trigger ball drop" << std::endl;
                        if (curriculum->session_state == SessionRunning &&
                            curriculum->state == TR_WAIT_BALL_TRIGGER) {
                            curriculum->state = TR_BALL_DROP;
                        }
                        break;
                    }

                    default:
                        break;
                    }

                    // uint8_t *buffer_pointer = evnt.packet->data;
                    // auto server_control =
                    // FetchGame::GetServer(buffer_pointer); if
                    // (server_control->signal_type() ==
                    //     FetchGame::SignalType_INDIGO_TRIAL_TRIGGER) {
                    //     std::cout << "trigger ball drop" << std::endl;
                    //     if (curriculum->session_state == SessionRunning) {
                    //         if (curriculum->state == TR_WAIT_BALL_TRIGGER) {
                    //             curriculum->state = TR_BALL_DROP;
                    //         }
                    //     }
                    // } else if (server_control->signal_type() ==
                    //            FetchGame::SignalType_CalibrationNextPose) {
                    //     std::cout << "calib next pose" << std::endl;
                    //     calib_state = CalibNextPose;
                    // }
                    //
                    //
                    //
                    // auto enet_scene = FetchGame::GetScene(buffer_pointer);
                    // auto enet_ramp = enet_scene->ramp();
                    // ramp_object.pos.x  = enet_ramp->position()->x();
                    // ramp_object.pos.y  = enet_ramp->position()->y();
                    // ramp_object.pos.z  = enet_ramp->position()->z();
                    // ramp_object.orien = enet_ramp->orientation();
                    // f32 ramp_angle_degree = degrees(ramp_object.orien);
                    // std::cout << "Ramp: " << ramp_object.pos.x << ", "  <<
                    // ramp_object.pos.y << ", " << ramp_object.pos.z << "," <<
                    // "at angle (degrees):" << ramp_angle_degree << std::endl;
                    enet_packet_destroy(evnt.packet);
                } break;

                // Server has disconnected
                case ENET_EVENT_TYPE_DISCONNECT: {
                    if (evnt.peer == orange_connection) {
                        printf("Network: Orange has disconnected!\n");
                    } else if (evnt.peer == shelter_context.peer) {
                        printf("Network: SimpleShelter has "
                               "disconnected!\n");
                    }
                } break;
                }
            });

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
            if (ImGui::Begin("Robot Control")) {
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
                        connect_peer(&client, 192, 168, 20, 40, 7777);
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
                if (orange_connected) {
                    ImGui::Text("%s", enum_names_calib_state()[calib_state]);
                } else {
                    ImGui::Text("%s", "Not connected");
                }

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

            if (!robot_activate) {
                if (ImGui::Button("Start Jogging")) {
                    robot_activate = true;
                    for (u32 i = 0; i < robot_rig->num_robots; i++) {
                        auto &r = robot_rig->robots[i];
                        r.control_state.activate = true;
                        r.control_state.mode = JogMode;
                        r.queue = new TSQueue<ThreadMessage>;

                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;

                        r.thread = new std::thread(
                            &robot_jog, robot_rig, i,
                            &joint_position[joint_start_pos],
                            &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }
                }
            } else {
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

            int selected = g_selected_robot.load(std::memory_order_relaxed);
            const char *items[] = {"Robot 0", "Robot 1", "Robot 2"};

            if (ImGui::Combo("Jog Robot", &selected, items,
                             IM_ARRAYSIZE(items))) {
                g_selected_robot.store(selected, std::memory_order_release);
            }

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

            Cmd c = Cmd::IDLE;
            if (up_held)
                c = Cmd::UP;
            else if (down_held)
                c = Cmd::DOWN;
            else if (left_held)
                c = Cmd::LEFT;
            else if (right_held)
                c = Cmd::RIGHT;

            g_cmd.store(c, std::memory_order_release);

            // --- Gripper buttons (edge-triggered) ---
            ImGui::SeparatorText("Gripper");

            ImGui::BeginDisabled(!robot_activate); // disable when not active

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

            if (ImGui::Button("Initial Position")) {
                for (int i = 0; i < 3; i++) {
                    mj_objects_to_initial_pose(&robot_rig->ramps[i], &mj_c,
                                               false);
                    mj_objects_to_initial_pose(&robot_rig->containers[i], &mj_c,
                                               false);
                    mj_objects_to_initial_pose(&robot_rig->balls[i], &mj_c,
                                               true);
                    mj_objects_to_initial_pose(&robot_rig->give_balls[i], &mj_c,
                                               true);
                }
            }

            ImGui::TextDisabled("Name:");
            ImGui::SameLine();
            ImGui::Text("%s", curriculum->name.c_str());
            ImGui::SameLine();
            ImGui::TextDisabled("Total Trials:");
            ImGui::SameLine();
            ImGui::Text("%zu", curriculum->exp_curr.size());
            ImGui::SameLine();
            ImGui::TextDisabled("Balls Per Robot:");
            ImGui::SameLine();
            ImGui::Text("[%d, %d, %d]", curriculum->balls_per_robot[0],
                        curriculum->balls_per_robot[1],
                        curriculum->balls_per_robot[2]);

            static ImGuiTableFlags scroll_table_flags =
                ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                ImGuiTableFlags_BordersOuter | ImGuiTableFlags_BordersV |
                ImGuiTableFlags_Resizable | ImGuiTableFlags_Reorderable |
                ImGuiTableFlags_Hideable;
            const float TEXT_BASE_HEIGHT =
                ImGui::GetTextLineHeightWithSpacing();
            ImVec2 outer_size = ImVec2(0.0f, TEXT_BASE_HEIGHT * 8);

            if (ImGui::BeginTable("TrialSelectionTable", 1, scroll_table_flags,
                                  outer_size)) {
                ImGui::TableSetupColumn("##trial_in_curr",
                                        ImGuiTableColumnFlags_None);

                ImGuiListClipper clipper;
                clipper.Begin(curriculum->exp_curr.size());

                while (clipper.Step()) {
                    for (int i = clipper.DisplayStart; i < clipper.DisplayEnd;
                         i++) {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);

                        bool style_changed = false;
                        if (curriculum->session_state == SessionRunning) {
                            if (i == curriculum->which_trial) {
                                ImGui::PushStyleColor(
                                    ImGuiCol_Text,
                                    ImVec4(0.8f, 0.2f, 0.9f,
                                           1.0f)); // vibrant purple
                                style_changed = true;
                            }
                        }
                        std::string label =
                            std::to_string(i) + ": " +
                            curriculum->exp_curr[i].name.c_str();
                        if (ImGui::Selectable(
                                label.c_str(), selected_trial == i,
                                ImGuiSelectableFlags_SpanAllColumns)) {
                            selected_trial = i;
                            trial_update_mj_objects(
                                robot_rig, &curriculum->exp_curr[i], &mj_c);
                            interactive_trial =
                                curriculum->exp_curr[selected_trial];
                        };

                        if (style_changed) {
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

            if (ImGui::Button(ICON_FK_ARROW_UP)) {
                if (selected_trial > 0) {
                    Trial temp_trial = curriculum->exp_curr[selected_trial - 1];
                    curriculum->exp_curr[selected_trial - 1] =
                        curriculum->exp_curr[selected_trial];
                    curriculum->exp_curr[selected_trial] = temp_trial;
                    selected_trial--;
                }
            }

            ImGui::SameLine();

            if (ImGui::Button(ICON_FK_ARROW_DOWN)) {
                if (selected_trial < curriculum->exp_curr.size() - 1) {
                    Trial temp_trial = curriculum->exp_curr[selected_trial + 1];
                    curriculum->exp_curr[selected_trial + 1] =
                        curriculum->exp_curr[selected_trial];
                    curriculum->exp_curr[selected_trial] = temp_trial;
                    selected_trial++;
                }
            }

            static std::string curr_name;
            if (ImGui::InputText("##Curr Name", prefix_buf, 64)) {
                curr_name = prefix_buf;
            }

            ImGui::SameLine();
            if (ImGui::Button("Save")) {
                std::string filename;
                if (curr_name.empty()) {
                    current_date_time(temp_string);
                    filename = indigo_root_dir_str + "/curriculum/" +
                               std::string(temp_string) + ".bin";
                } else {
                    filename = indigo_root_dir_str + "/curriculum/" +
                               curr_name + ".bin";
                }
                save_curriculum(curriculum, filename);
            }

            if (ImGui::Button("Load")) {
                IGFD::FileDialogConfig config;
                config.countSelectionMax = 1;
                config.path = indigo_root_dir_str + "/curriculum";
                config.flags = ImGuiFileDialogFlags_Modal;
                ImGuiFileDialog::Instance()->OpenDialog(
                    "ChooseCurr", "Choose Curriculum", ".bin", config);
            }
            ImGui::SameLine();
            ImGui::Checkbox("Merge", &merge_load);
            ImGui::SameLine();
            ImGui::Checkbox("Old format", &curr_old_format);
            ImGui::End();
        }

        if (ImGuiFileDialog::Instance()->Display("ChooseCurr")) {
            if (ImGuiFileDialog::Instance()->IsOk()) {
                auto selected_file =
                    ImGuiFileDialog::Instance()->GetSelection();
                curr_name = selected_file.begin()->second;
                if (curr_old_format) {
                    load_curriculum_v0(curriculum, curr_name, merge_load);
                } else {
                    load_curriculum(curriculum, curr_name, merge_load);
                }
            }
            // close
            ImGuiFileDialog::Instance()->Close();
        }

        {
            ImGui::Begin("Parameters");

            static int ramp_selected = -1;
            static int obstacle_selected = -1;
            static int ball_selected = -1;
            static int give_ball_selected = -1;

            ImGui::Checkbox("close_loop", &interactive_trial.is_close_loop);

            if (ImGui::BeginTable("Ramp Selection", 3,
                                  ImGuiTableFlags_Resizable |
                                      ImGuiTableFlags_NoSavedSettings |
                                      ImGuiTableFlags_Borders)) {
                ImGui::TableNextRow(); // single row for all 3 ramps

                for (int n = 0; n < 3; n++) {
                    ImGui::TableNextColumn();
                    ImGui::PushID(n);

                    char label[32];
                    snprintf(label, sizeof(label), "Ramp %d", n);

                    if (ImGui::Selectable(label, ramp_selected == n))
                        ramp_selected = n;

                    // Right-click context popup anchored to this
                    // selectable
                    if (ImGui::BeginPopupContextItem("RampStatePopup")) {
                        int object_state = interactive_trial.ramps[n].state;
                        bool changed = false;

                        changed |= ImGui::RadioButton("OFFARENA", &object_state,
                                                      OFFARENA);
                        ImGui::SameLine();
                        changed |= ImGui::RadioButton("ONARENA", &object_state,
                                                      ONARENA);

                        if (changed) {
                            interactive_trial.ramps[n].state =
                                static_cast<ObjectState>(object_state);

                            if (object_state == ONARENA) {
                                // default placement for ramp when
                                // turning on
                                interactive_trial.ramps[n].xyz = {512.0f, 0.0f,
                                                                  75.05f};
                            }

                            // Update ramp in sim
                            mj_object_type_update(&robot_rig->ramps[n],
                                                  &interactive_trial.ramps[n],
                                                  &mj_c);

                            // Keep ball state consistent when ramp
                            // toggles
                            if (object_state == OFFARENA) {
                                interactive_trial.balls[n].state = OFFARENA;
                                mj_object_type_update(
                                    &robot_rig->balls[n],
                                    &interactive_trial.balls[n], &mj_c);
                            } else { // ONARENA
                                // Refresh ball with current
                                // ramp/obstacle context
                                mj_ball_update(
                                    &robot_rig->balls[n],
                                    &interactive_trial.ramps[n],
                                    &interactive_trial
                                         .containers[n], // <-- bugfix: use n,
                                                         // not ball_selected
                                    &interactive_trial.balls[n], &mj_c);
                            }

                            ImGui::CloseCurrentPopup();
                        }

                        ImGui::EndPopup();
                    }

                    ImGui::PopID();
                }

                ImGui::EndTable();
            }

            if (ImGui::BeginTable("Container Selection", 3,
                                  ImGuiTableFlags_Resizable |
                                      ImGuiTableFlags_NoSavedSettings |
                                      ImGuiTableFlags_Borders)) {
                ImGui::TableNextRow(); // just one row for all 3
                                       // obstacles

                for (int n = 0; n < 3; n++) {
                    ImGui::TableNextColumn(); // move to column n

                    ImGui::PushID(n);

                    char label[32];
                    snprintf(label, sizeof(label), "Container %d", n);

                    if (ImGui::Selectable(label, obstacle_selected == n))
                        obstacle_selected = n;

                    // Right-click popup (state)
                    if (ImGui::BeginPopupContextItem("ContainerStatePopup")) {
                        int object_state =
                            interactive_trial.containers[n].state;
                        bool changed = false;

                        changed |= ImGui::RadioButton("OFFARENA", &object_state,
                                                      OFFARENA);
                        ImGui::SameLine();
                        changed |= ImGui::RadioButton("ONARENA", &object_state,
                                                      ONARENA);

                        if (changed) {
                            interactive_trial.containers[n].state =
                                static_cast<ObjectState>(object_state);
                            if (object_state == ONARENA) {
                                interactive_trial.containers[n].xyz = {512, 0,
                                                                       50.0f};
                            }
                            mj_object_type_update(
                                &robot_rig->containers[n],
                                &interactive_trial.containers[n], &mj_c);
                            ImGui::CloseCurrentPopup();
                        }

                        ImGui::EndPopup();
                    }

                    ImGui::PopID();
                }

                ImGui::EndTable();
            }

            if (ImGui::BeginTable("Ball Selection", 3,
                                  ImGuiTableFlags_Resizable |
                                      ImGuiTableFlags_NoSavedSettings |
                                      ImGuiTableFlags_Borders)) {
                ImGui::TableNextRow(); // single row for all 3 balls

                for (int n = 0; n < 3; n++) {
                    ImGui::TableNextColumn();
                    ImGui::PushID(n);

                    char label[32];
                    snprintf(label, sizeof(label), "Ball %d", n);

                    if (ImGui::Selectable(label, ball_selected == n))
                        ball_selected = n;

                    // Right-click popup anchored to this item
                    if (ImGui::BeginPopupContextItem("BallStatePopup")) {
                        int object_state = interactive_trial.balls[n].state;
                        bool changed = false;

                        // Layout: OFFARENA | ONRAMP | ONCONTAINER |
                        // ONARENA
                        changed |= ImGui::RadioButton("OFFARENA", &object_state,
                                                      OFFARENA);
                        ImGui::SameLine();
                        changed |=
                            ImGui::RadioButton("ONRAMP", &object_state, ONRAMP);
                        ImGui::SameLine();
                        changed |= ImGui::RadioButton(
                            "ONCONTAINER", &object_state, ONCONTAINER);
                        ImGui::SameLine();
                        changed |= ImGui::RadioButton("ONARENA", &object_state,
                                                      ONARENA);

                        if (changed) {
                            interactive_trial.balls[n].state =
                                static_cast<ObjectState>(object_state);

                            // Optional default placements for
                            // convenience
                            switch (object_state) {
                            case ONRAMP:
                            case ONCONTAINER:
                                interactive_trial.balls[n].xyz = {0.0f, 0.0f,
                                                                  100.0f};
                                break;
                            case ONARENA:
                                interactive_trial.balls[n].xyz = {512.0f, 0.0f,
                                                                  180.0f};
                                break;
                            default:
                                break; // OFFARENA
                            }

                            // Update sim (use the path your engine
                            // expects)
                            if (object_state == OFFARENA) {
                                mj_object_type_update(
                                    &robot_rig->balls[n],
                                    &interactive_trial.balls[n], &mj_c);
                            } else if (object_state == ONARENA) {
                                mj_ball_update(&robot_rig->balls[n],
                                               &interactive_trial.ramps[n],
                                               &interactive_trial.containers[n],
                                               &interactive_trial.balls[n],
                                               &mj_c);
                            } else {
                                mj_ball_update(&robot_rig->balls[n],
                                               &interactive_trial.ramps[n],
                                               &interactive_trial.containers[n],
                                               &interactive_trial.balls[n],
                                               &mj_c);
                            }

                            ImGui::CloseCurrentPopup();
                        }

                        ImGui::EndPopup();
                    }

                    ImGui::PopID();
                }

                ImGui::EndTable();
            }

            if (ImGui::BeginTable("Give Ball Selection", 3,
                                  ImGuiTableFlags_Resizable |
                                      ImGuiTableFlags_NoSavedSettings |
                                      ImGuiTableFlags_Borders)) {
                ImGui::TableNextRow(); // single row, 3 columns

                for (int n = 0; n < 3; n++) {
                    ImGui::TableNextColumn();
                    ImGui::PushID(n); // make popup IDs unique per column

                    char label[32];
                    snprintf(label, sizeof(label), "GiveBall %d", n);

                    if (ImGui::Selectable(label, give_ball_selected == n))
                        give_ball_selected = n;

                    // Right-click context popup (state)
                    if (ImGui::BeginPopupContextItem("GiveBallStatePopup")) {
                        int object_state =
                            interactive_trial.give_balls[n].state;
                        bool changed = false;

                        changed |= ImGui::RadioButton("OFFARENA", &object_state,
                                                      OFFARENA);
                        ImGui::SameLine();
                        changed |= ImGui::RadioButton("ONARENA", &object_state,
                                                      ONARENA);

                        if (changed) {
                            interactive_trial.give_balls[n].state =
                                static_cast<ObjectState>(object_state);

                            if (object_state == ONARENA) {
                                // set a default spawn/placement when
                                // turning on
                                interactive_trial.give_balls[n].xyz = {
                                    512.0f, 0.0f, 180.0f};
                                // Update ball + dependencies
                                mj_ball_update(&robot_rig->give_balls[n],
                                               &interactive_trial.ramps[n],
                                               &interactive_trial.containers[n],
                                               &interactive_trial.give_balls[n],
                                               &mj_c);
                            } else {
                                // Update off-arena state
                                mj_object_type_update(
                                    &robot_rig->give_balls[n],
                                    &interactive_trial.give_balls[n], &mj_c);
                                // (Optional) If your pipeline expects
                                // mj_ball_update always, you can call
                                // it here instead of
                                // mj_object_type_update.
                            }

                            ImGui::CloseCurrentPopup();
                        }

                        ImGui::EndPopup();
                    }

                    ImGui::PopID();
                }

                ImGui::EndTable();
            }

            if (ramp_selected > -1) {
                if (interactive_trial.ramps[ramp_selected].state == ONARENA) {
                    if (ImGui::SliderFloat(
                            "Ramp X",
                            &interactive_trial.ramps[ramp_selected].xyz.x, -700,
                            700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ramp Y",
                            &interactive_trial.ramps[ramp_selected].xyz.y, -700,
                            700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ramp Z",
                            &interactive_trial.ramps[ramp_selected].xyz.z, 0,
                            100)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    f32 object_angle =
                        degrees(interactive_trial.ramps[ramp_selected].rz);
                    if (ImGui::SliderFloat("Ramp Angle", &object_angle, -180,
                                           180)) {
                        interactive_trial.ramps[ramp_selected].rz =
                            radians(object_angle);
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                }
            }
            ImGui::Separator();

            if (obstacle_selected > -1) {
                {
                    if (interactive_trial.containers[obstacle_selected].state ==
                        ONARENA) {
                        if (ImGui::SliderFloat(
                                "Obstacle X",
                                &interactive_trial.containers[obstacle_selected]
                                     .xyz.x,
                                -700, 700)) {
                            trial_update_mj_objects(robot_rig,
                                                    &interactive_trial, &mj_c);
                        }

                        if (ImGui::SliderFloat(
                                "Obstacle Y",
                                &interactive_trial.containers[obstacle_selected]
                                     .xyz.y,
                                -700, 700)) {
                            trial_update_mj_objects(robot_rig,
                                                    &interactive_trial, &mj_c);
                        }

                        if (ImGui::SliderFloat(
                                "Obstacle Z",
                                &interactive_trial.containers[obstacle_selected]
                                     .xyz.z,
                                0, 100)) {
                            trial_update_mj_objects(robot_rig,
                                                    &interactive_trial, &mj_c);
                        }

                        f32 object_angle = degrees(
                            interactive_trial.containers[obstacle_selected].rz);
                        if (ImGui::SliderFloat("Obstacle Angle", &object_angle,
                                               -180, 180)) {
                            interactive_trial.containers[obstacle_selected].rz =
                                radians(object_angle);
                            trial_update_mj_objects(robot_rig,
                                                    &interactive_trial, &mj_c);
                        }
                    }
                }
            }
            ImGui::Separator();

            if (ball_selected > -1) {
                if (interactive_trial.balls[ball_selected].state == ONRAMP) {
                    if (ImGui::SliderFloat(
                            "Ball Drop Height",
                            &interactive_trial.balls[ball_selected].xyz.z, 0,
                            110.05)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    // if (ImGui::Button("Update Drop Height")) {
                    //     exp_curr[selected_trial].balls[ramp_selected].xyz.z
                    //     =
                    //     interactive_trial.balls[ramp_selected].xyz.z;
                    // }

                } else if (interactive_trial.balls[ball_selected].state ==
                           ONARENA) {
                    if (ImGui::SliderFloat(
                            "Ball X",
                            &interactive_trial.balls[ball_selected].xyz.x, -700,
                            700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ball Y",
                            &interactive_trial.balls[ball_selected].xyz.y, -700,
                            700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ball Z",
                            &interactive_trial.balls[ball_selected].xyz.z, 0,
                            200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                } else if (interactive_trial.balls[ball_selected].state ==
                           ONCONTAINER) {
                    if (ImGui::SliderFloat(
                            "Ball Drop Height",
                            &interactive_trial.balls[ball_selected].xyz.z, 0,
                            200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                }
            }

            if (give_ball_selected > -1) {
                if (interactive_trial.give_balls[give_ball_selected].state ==
                    ONARENA) {
                    if (ImGui::SliderFloat(
                            "Ball X",
                            &interactive_trial.give_balls[give_ball_selected]
                                 .xyz.x,
                            -700, 700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ball Y",
                            &interactive_trial.give_balls[give_ball_selected]
                                 .xyz.y,
                            -700, 700)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }

                    if (ImGui::SliderFloat(
                            "Ball Z",
                            &interactive_trial.give_balls[give_ball_selected]
                                 .xyz.z,
                            0, 200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                }
            }

            if (ImGui::InputText("Trial name", trial_name, 32)) {
                interactive_trial.name = trial_name;
            };

            if (ImGui::Button("Update Selected Trial")) {
                my_logger->info("Update Selected Trial");
                curriculum->exp_curr[selected_trial] = interactive_trial;
            }

            if (ImGui::Button("Create New Trial")) {
                selected_trial++;
                int new_trial_idx = curriculum->exp_curr.size();
                if (interactive_trial.name.empty()) {
                    interactive_trial.name = std::to_string(new_trial_idx);
                }
                curriculum->exp_curr.insert(curriculum->exp_curr.begin() +
                                                selected_trial,
                                            interactive_trial);
            }

            if (selected_trial != -1) {
                if (ImGui::Button("Delete Trial") ||
                    (io.KeyShift &&
                     ImGui::IsKeyPressed(ImGuiKey_Backspace, false))) {
                    curriculum->exp_curr.erase(curriculum->exp_curr.begin() +
                                               selected_trial);
                    selected_trial--;
                    if (selected_trial == -1) {
                        selected_trial = 0;
                    }
                    interactive_trial = curriculum->exp_curr[selected_trial];
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
            }

            if (ImGui::Button("Update Selected Give Ball All")) {
                my_logger->info("Update Selected Give Ball All");
                for (int i = 0; i < curriculum->exp_curr.size(); i++) {
                    curriculum->exp_curr[i]
                        .give_balls[give_ball_selected]
                        .state =
                        interactive_trial.give_balls[give_ball_selected].state;
                    curriculum->exp_curr[i]
                        .give_balls[give_ball_selected]
                        .xyz.x =
                        interactive_trial.give_balls[give_ball_selected].xyz.x;
                    curriculum->exp_curr[i]
                        .give_balls[give_ball_selected]
                        .xyz.y =
                        interactive_trial.give_balls[give_ball_selected].xyz.y;
                    curriculum->exp_curr[i]
                        .give_balls[give_ball_selected]
                        .xyz.z =
                        interactive_trial.give_balls[give_ball_selected].xyz.z;
                }
            }

            // if (ImGui::Button("Get ramp pose")) {
            //     mju_printMat(&mj_c.d->qpos[ramp_object.mju_id], 1,
            //     7);
            // }

            // if (ImGui::Button(ramp_object.mocap? "Stop mocap": "Start
            // mocap")) {
            //     ramp_object.mocap = !ramp_object.mocap;
            // }

            if (ImGui::Button("Mirror Selected Trial")) {
                Trial *trial_to_mirror = &curriculum->exp_curr[selected_trial];
                // swap left and right ramp
                ObjectVariables temp_object;
                memcpy((void *)&temp_object, (void *)&trial_to_mirror->ramps[0],
                       sizeof(temp_object));
                memcpy((void *)&trial_to_mirror->ramps[0],
                       (void *)&trial_to_mirror->ramps[2], sizeof(temp_object));
                memcpy((void *)&trial_to_mirror->ramps[2], (void *)&temp_object,
                       sizeof(temp_object));

                if (trial_to_mirror->ramps[2].state == ONARENA) {
                    trial_to_mirror->ramps[2].xyz.y =
                        -trial_to_mirror->ramps[2].xyz.y;
                    trial_to_mirror->ramps[2].rz =
                        -trial_to_mirror->ramps[2].rz;
                }

                if (trial_to_mirror->ramps[0].state == ONARENA) {
                    trial_to_mirror->ramps[0].xyz.y =
                        -trial_to_mirror->ramps[0].xyz.y;
                    trial_to_mirror->ramps[0].rz =
                        -trial_to_mirror->ramps[0].rz;
                }

                // mirror the ball on the ramp
                memcpy((void *)&temp_object, (void *)&trial_to_mirror->balls[0],
                       sizeof(temp_object));
                memcpy((void *)&trial_to_mirror->balls[0],
                       (void *)&trial_to_mirror->balls[2], sizeof(temp_object));
                memcpy((void *)&trial_to_mirror->balls[2], (void *)&temp_object,
                       sizeof(temp_object));

                trial_update_mj_objects(robot_rig, trial_to_mirror, &mj_c);
            }

            if (ImGui::Button("Mirror All")) {
                for (int i = 0; i < curriculum->exp_curr.size(); i++) {
                    Trial *trial_to_mirror = &curriculum->exp_curr[i];
                    // swap left and right ramp
                    ObjectVariables temp_object;
                    memcpy((void *)&temp_object,
                           (void *)&trial_to_mirror->ramps[0],
                           sizeof(temp_object));
                    memcpy((void *)&trial_to_mirror->ramps[0],
                           (void *)&trial_to_mirror->ramps[2],
                           sizeof(temp_object));
                    memcpy((void *)&trial_to_mirror->ramps[2],
                           (void *)&temp_object, sizeof(temp_object));

                    if (trial_to_mirror->ramps[2].state == ONARENA) {
                        trial_to_mirror->ramps[2].xyz.y =
                            -trial_to_mirror->ramps[2].xyz.y;
                        trial_to_mirror->ramps[2].rz =
                            -trial_to_mirror->ramps[2].rz;
                    }

                    if (trial_to_mirror->ramps[0].state == ONARENA) {
                        trial_to_mirror->ramps[0].xyz.y =
                            -trial_to_mirror->ramps[0].xyz.y;
                        trial_to_mirror->ramps[0].rz =
                            -trial_to_mirror->ramps[0].rz;
                    }

                    // mirror the ball on the ramp
                    memcpy((void *)&temp_object,
                           (void *)&trial_to_mirror->balls[0],
                           sizeof(temp_object));
                    memcpy((void *)&trial_to_mirror->balls[0],
                           (void *)&trial_to_mirror->balls[2],
                           sizeof(temp_object));
                    memcpy((void *)&trial_to_mirror->balls[2],
                           (void *)&temp_object, sizeof(temp_object));
                }
                if (selected_trial != -1) {
                    trial_update_mj_objects(
                        robot_rig, &curriculum->exp_curr[selected_trial],
                        &mj_c);
                }
            }

            if (ImGui::TreeNode("Rig Objects")) {
                {
                    const char *items[] = {"Ramp0",     "Ramp1",
                                           "Ramp2",     "Obstacle0",
                                           "Obstacle1", "Obstacle2"};
                    static int item_current = 0;
                    ImGui::Combo("Objects", &item_current, items,
                                 IM_ARRAYSIZE(items));

                    int obj_idx;
                    RigidObject *selected_obj;
                    if (item_current < 3) {
                        obj_idx = item_current;
                        selected_obj = &robot_rig->ramps[obj_idx];
                    } else {
                        obj_idx = item_current - 3;
                        selected_obj = &robot_rig->containers[obj_idx];
                    }

                    std::stringstream ss_qpos;
                    for (int j = 0; j < 7; j++) {
                        if (j != 0) {
                            ss_qpos << ",";
                        }
                        ss_qpos << std::fixed << std::setprecision(3)
                                << mj_c.d->qpos[selected_obj->mju_id + j];
                    }
                    std::string s_qpos = ss_qpos.str();
                    ImGui::Text("%s", s_qpos.c_str());
                }
                ImGui::TreePop();
            }

            ImGui::End();
        }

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
                            &joint_position[joint_start_pos],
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
                                connect_peer(&client, 192, 168, 20, 40, 7777);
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

                    if (orange_connected) {
                        enet_peer_disconnect(orange_connection, 0);
                    } else {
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
                }

                if (ImGui::Button("Reward 50ul")) {
                    curriculum->acc_reward += 0.05;
                    my_logger->info("Reward 50ul");
                    ENetPacket *packet = enet_packet_create(
                        "dispense;r1;50\n", strlen("dispense;r1;50\n") + 1,
                        ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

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
                            &joint_position[joint_start_pos],
                            &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    } else {
                        robot_rig->robots[i].thread->join();
                    }
                }

                if (ImGui::Button("Robot Jnts")) {
                    u32 joint_start_pos = i * 7;
                    for (int j = 0; j < 6; j++) {
                        std::cout << joint_position[joint_start_pos + j] << " ";
                    }
                    std::cout << std::endl;
                }

                if (ImGui::Button("Qpos")) {
                    for (int i = 0; i < 120; i++) {
                        std::cout << mj_c.d->qpos[i] << " ";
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

    enet_release(&client);
    deinitialize_mujoco(&mj_c);
    gx_cleanup(window);
    return 0;
}
