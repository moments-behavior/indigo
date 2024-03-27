// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#define ENET_IMPLEMENTATION
#include "gx_helper.h"
#include "FrameBuffer.h"
#include "robot_control.h"
#include <chrono>
#include "IconsForkAwesome.h"
#include "utility.h"
#include <string.h>
#include "imgui_internal.h"
#include "imgui.h"
#include <stdio.h>
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
#include <enet/enet.h>
#include "fetch_generated.h"
#include "math.h"
#include "mujoco_helper.h"
#include "robot_base.h"
#include "robot_thread.h"
#include "network.h"
#include <imfilebrowser.h>
#include "trial_generator.h"

// A nice way of printing out the system time
std::string CurrentTimeStr()
{
    time_t now = time(NULL);
    return std::string(ctime(&now));
}
#define CURRENT_TIME_STR CurrentTimeStr().c_str()

// Main code
int main(int argc, const char **argv)
{
    // enet
    if (enet_initialize() != 0)
    {
        printf("Network innitialize failed.");
    }

    ENetPeer *orange_connection;

    EnetContext client;
    if (enet_initialize(&client, 0, 2))
    {
        printf("Network Initialized!\n");
    }

    // for simple shelter
    ShelterContext shelter_context;

    mj_context mj_c;
    initialize_mujoco_data(&mj_c);

    u32 win_width = 1920;
    u32 win_height = 1080;
    // window
    gx_context *window = (gx_context *)malloc(sizeof(gx_context));
    *window = (gx_context){
        .swap_interval = 1, // use vsync
        .width = win_width,
        .height = win_height,
        .render_target_title = (char *)malloc(100), // window title
        .glsl_version = (char *)malloc(100)};
    render_initialize_target(window);

    FrameBuffer sceneBuffer(win_width, win_height);
    sceneBuffer.Bind();
    set_mujoco_scene(&mj_c);
    mjrRect viewport = mjr_maxViewport(&mj_c.con);
    sceneBuffer.Unbind();
    set_mujoco_camera(&mj_c);
    mjcb_control = my_controller;

    RobotRig *robot_rig = (RobotRig *)malloc(sizeof(robot_rig));
    initialize_robot_rig_2c349(robot_rig);
    initialize_scene_objects(robot_rig, &mj_c);

    load_robot_configs(robot_rig, "config/2c349_robots2");

    std::vector<Trial> exp_curr;
    generate_obstacle_ramp(exp_curr);
    // generate_ramp_orientation_locations(exp_curr);
    // generate_4_ramp_locations(exp_curr);


    TrialData trial_data;
    bool show_debug_window = false;
    bool robot_offline = false;
    bool robot_activate = false;

    ImGuiIO &io = ImGui::GetIO();
    (void)io;

    f32 last_time = tick();
    f32 current_time = tick();

    flatbuffers::FlatBufferBuilder builder(1024);
    Trial interactive_trial; 
    int selected_trial = -1;
    
    ImGui::FileBrowser file_dialog(ImGuiFileBrowserFlags_CreateNewDir);


    while (!glfwWindowShouldClose(window->render_target))
    {
        // networking
        current_time = tick();
        // Handle All Incoming Packets and Send any enqued packets, does this need to be on another thread?
        service_network(&client, current_time - last_time, [&](const ENetEvent &evnt)
                        {
            switch (evnt.type)
                {
                //New connection request or an existing peer accepted our connection request
                case ENET_EVENT_TYPE_CONNECT:
                    {
                        if (evnt.peer == orange_connection)
                        {
                            printf("Network: Successfully connected to Orange! \n");
                            cbot_send_bringup_message(&client, builder, orange_connection);
                        }
                        if (evnt.peer == shelter_context.peer)
                        {
                            printf("Network: Successfully connected to SimpleShelter! \n");
                        }
                    }
                    break;


                //Server has sent us a new packet
                case ENET_EVENT_TYPE_RECEIVE:
                    {
                        printf ("\n A packet of length %u was received from %s on channel %u.\n",
                                evnt.packet -> dataLength,
                                evnt.peer -> data,
                                evnt.channelID);

                        uint8_t* buffer_pointer = evnt.packet->data;
                        // parse data
                        auto server_control = FetchGame::GetServer(buffer_pointer);
                        if (server_control->signal_type() == FetchGame::SignalType_CBOT_TRIAL_TRIGGER) {
                            std::cout << "trigger ball drop" << std::endl;
                            if (trial_data.activate)
                            {
                                if (trial_data.state == TR_WAIT_BALL_TRIGGER)
                                {
                                    trial_data.state = TR_BALL_DROP;
                                }
                            }
                        }
                        // auto enet_scene = FetchGame::GetScene(buffer_pointer);
                        // auto enet_ramp = enet_scene->ramp();
                        // ramp_object.pos.x  = enet_ramp->position()->x();
                        // ramp_object.pos.y  = enet_ramp->position()->y();
                        // ramp_object.pos.z  = enet_ramp->position()->z();
                        // ramp_object.orien = enet_ramp->orientation();
                        // f32 ramp_angle_degree = degrees(ramp_object.orien);
                        // std::cout << "Ramp: " << ramp_object.pos.x << ", "  << ramp_object.pos.y << ", " << ramp_object.pos.z << "," << "at angle (degrees):" << ramp_angle_degree << std::endl;
                        enet_packet_destroy(evnt.packet);
                    }
                    break;

                //Server has disconnected
                case ENET_EVENT_TYPE_DISCONNECT:
                    {
                        if (evnt.peer == orange_connection) {
                            printf("Network: Orange has disconnected!\n");
                        } else if (evnt.peer == shelter_context.peer)
                        {
                            printf("Network: SimpleShelter has disconnected!\n");
                        }
                    }
                    break;
                } });

        step_mujoco(&mj_c);
        sceneBuffer.Bind();
        mujoco_update_render_scene(&mj_c, viewport);
        sceneBuffer.Unbind();
        create_new_frame();

        {
            ImGui::Begin("Scene");
            ImGui::BeginChild("GameRender");
            float width = ImGui::GetContentRegionAvail().x;
            float height = ImGui::GetContentRegionAvail().y;

            ImGui::ImageButton(
                (ImTextureID)sceneBuffer.getFrameTexture(),
                ImGui::GetContentRegionAvail(),
                ImVec2(0, 1),
                ImVec2(1, 0));

            static ImVec2 scrolling(0.0f, 0.0f);
            ImVec2 canvas_p0 = ImGui::GetCursorScreenPos(); // ImDrawList API uses screen coordinates!

            const bool is_hovered = ImGui::IsItemHovered();                            // Hovered
            const bool is_active = ImGui::IsItemActive();                              // Held
            const ImVec2 origin(canvas_p0.x + scrolling.x, canvas_p0.y + scrolling.y); // Lock scrolled origin
            const ImVec2 mouse_pos_in_canvas(io.MousePos.x - origin.x, io.MousePos.y - origin.y);
            ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);

            if (is_hovered)
            {
                ImVec2 drag_delta_right = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
                mjv_moveCamera(mj_c.m, mjMOUSE_MOVE_H, 5 * sign(drag_delta_right.x) / height, 5 * sign(drag_delta_right.y) / height, &mj_c.scn, &mj_c.cam);

                ImVec2 drag_delta_left = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
                mjv_moveCamera(mj_c.m, mjMOUSE_ROTATE_H, 5 * sign(drag_delta_left.x) / height, 5 * sign(drag_delta_left.y) / height, &mj_c.scn, &mj_c.cam);

                float wheel = ImGui::GetIO().MouseWheel;
                if (wheel)
                {
                    mjv_moveCamera(mj_c.m, mjMOUSE_ZOOM, 0, wheel / 10.0, &mj_c.scn, &mj_c.cam);
                }
            }

            ImGui::EndChild();
            ImGui::End();
        }

        {
            if (ImGui::Begin("Robot Control"))
            {
                ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);
            }

            ImGui::Checkbox("Debug Window", &show_debug_window); // Edit bools storing our window open/close state
            ImGui::End();
        }

        {
            ImGui::Begin("Curriculum");

            if (ImGui::Button("Initial Position")) 
            {
                for (int i = 0; i < 3; i++)
                {
                    mj_objects_to_initial_pose(&robot_rig->ramps[i], &mj_c, false);
                    mj_objects_to_initial_pose(&robot_rig->obstacles[i], &mj_c, false);
                    mj_objects_to_initial_pose(&robot_rig->balls[i], &mj_c, true);
                }
            }

            
            if (ImGui::BeginTable("TrialSelectionTable", 1, ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Borders))
            {

                for (int i = 0; i < exp_curr.size(); i++)
                {
                    char label[64];
                    if  (i == trial_data.which_trial) {
                        sprintf(label, "Curr: %s", exp_curr[i].name.c_str());
                    } else {
                        strcpy(label, exp_curr[i].name.c_str());
                    }

                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    
                    if (ImGui::Selectable(label, selected_trial == i, ImGuiSelectableFlags_SpanAllColumns)) {
                        selected_trial = i;
                        trial_update_mj_objects(robot_rig, &exp_curr[i], &mj_c);
                        interactive_trial = exp_curr[selected_trial];
                    };
                }

                ImGui::EndTable();
            }

            if (ImGui::Button(ICON_FK_ARROW_UP))
            {
                if (selected_trial > 0) {
                    Trial temp_trial = exp_curr[selected_trial-1];
                    exp_curr[selected_trial-1] = exp_curr[selected_trial];
                    exp_curr[selected_trial] = temp_trial;
                    selected_trial--;
                }
            }

            ImGui::SameLine();


            if (ImGui::Button(ICON_FK_ARROW_DOWN))
            {
                if (selected_trial < exp_curr.size()-1) {
                    Trial temp_trial = exp_curr[selected_trial+1];
                    exp_curr[selected_trial+1] = exp_curr[selected_trial];
                    exp_curr[selected_trial] = temp_trial;
                    selected_trial++;
                }
            }
            
            if (ImGui::Button("Save Curriculum")) 
            {
                save_curriculum(exp_curr, builder);
            }

            if (ImGui::Button("Load Curriculum")) 
            {
                load_curriculum(exp_curr, builder);
            }

            ImGui::End();
        }

        {
            ImGui::Begin("Parameters");
            
            static int ramp_selected = -1;
            static int obstacle_selected = -1;
            static int ball_selected = -1;

            if (ImGui::BeginTable("Ramp Selection", 3, ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Borders))
            {
                for (int n = 0; n < 3; n++)
                {
                    char buf[32];
                    sprintf(buf, "Ramp %d", n);
                    ImGui::TableNextColumn();
                    if (ImGui::Selectable(buf, ramp_selected == n))
                        ramp_selected = n;

                    if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
                        ImGui::OpenPopup("RampStatePopup");
                    } 
                }

                if (ImGui::BeginPopup("RampStatePopup")) {
                    int e =  interactive_trial.ramps[ramp_selected].state;
                    if (ImGui::RadioButton("OFFARENA", &e, OFFARENA)) {
                        interactive_trial.ramps[ramp_selected].state = OFFARENA;
                        mj_object_type_update(&robot_rig->ramps[ramp_selected], &interactive_trial.ramps[ramp_selected], &mj_c);

                        // set ball off arena as well
                        interactive_trial.balls[ramp_selected].state = OFFARENA;
                        mj_object_type_update(&robot_rig->balls[ramp_selected], &interactive_trial.balls[ramp_selected], &mj_c);
                    }
                    ImGui::SameLine();
                    if (ImGui::RadioButton("ONARENA", &e, ONARENA)) {
                        interactive_trial.ramps[ramp_selected].state = ONARENA;
                        interactive_trial.ramps[ramp_selected].xyz = {512, 0, 75.05};
                        mj_object_type_update(&robot_rig->ramps[ramp_selected], &interactive_trial.ramps[ramp_selected], &mj_c);

                        // set ball on ramp 
                        interactive_trial.balls[ramp_selected].state = ONRAMP;
                        interactive_trial.balls[ramp_selected].xyz = {0, 0, 100.00};
                        mj_ball_update(&robot_rig->balls[ramp_selected], &interactive_trial.ramps[ramp_selected], &interactive_trial.balls[ramp_selected], &mj_c);
                    }
                    ImGui::EndPopup();
                }

                ImGui::EndTable();
            }


            if (ImGui::BeginTable("Obstacle Selection", 3, ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Borders))
            {
                for (int n = 0; n < 3; n++)
                {
                    char buf[32];
                    sprintf(buf, "Obstacle %d", n);
                    ImGui::TableNextColumn();
                    if (ImGui::Selectable(buf, obstacle_selected == n))
                        obstacle_selected = n;
                    
                    if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
                        ImGui::OpenPopup("ObstacleStatePopup");
                    } 
                }

                if (ImGui::BeginPopup("ObstacleStatePopup")) {
                    int e =  interactive_trial.obstacles[obstacle_selected].state;
                    if (ImGui::RadioButton("OFFARENA", &e, OFFARENA)) {
                        interactive_trial.obstacles[obstacle_selected].state = OFFARENA;
                        mj_object_type_update(&robot_rig->obstacles[obstacle_selected], &interactive_trial.obstacles[obstacle_selected], &mj_c);
                    }
                    ImGui::SameLine();
                    if (ImGui::RadioButton("ONARENA", &e, ONARENA)) {
                        interactive_trial.obstacles[obstacle_selected].state = ONARENA;
                        interactive_trial.obstacles[obstacle_selected].xyz = {512, 0, 50.00};
                        mj_object_type_update(&robot_rig->obstacles[obstacle_selected], &interactive_trial.obstacles[obstacle_selected], &mj_c);
                    }
                    ImGui::EndPopup();
                }

                ImGui::EndTable();
            }


            if (ImGui::BeginTable("Ball Selection", 3, ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Borders))
            {
                for (int n = 0; n < 3; n++)
                {
                    char buf[32];
                    sprintf(buf, "Ball %d", n);
                    ImGui::TableNextColumn();
                    if (ImGui::Selectable(buf, ball_selected == n))
                        ball_selected = n;

                    if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
                        ImGui::OpenPopup("BallStatePopup");
                    }
                }

                if (ImGui::BeginPopup("BallStatePopup")) {
                    int e =  interactive_trial.balls[ball_selected].state;
                    if (ImGui::RadioButton("OFFARENA", &e, OFFARENA)) {
                        interactive_trial.balls[ball_selected].state = OFFARENA;
                        mj_object_type_update(&robot_rig->balls[ball_selected], &interactive_trial.balls[ball_selected], &mj_c);
                    }
                    ImGui::SameLine();
                    if (ImGui::RadioButton("ONARENA", &e, ONARENA)) {
                        interactive_trial.balls[ball_selected].state = ONARENA;
                        interactive_trial.balls[ball_selected].xyz = {512, 0, 180};
                        mj_ball_update(&robot_rig->balls[ball_selected], &interactive_trial.ramps[ball_selected], &interactive_trial.balls[ball_selected], &mj_c);
                    }
                    ImGui::SameLine();
                    if (ImGui::RadioButton("ONRAMP", &e, ONRAMP)) {
                        interactive_trial.balls[ball_selected].state = ONRAMP;
                        interactive_trial.balls[ball_selected].xyz = {0, 0, 100.00};
                        mj_ball_update(&robot_rig->balls[ball_selected], &interactive_trial.ramps[ball_selected], &interactive_trial.balls[ball_selected], &mj_c);
                    }
                    ImGui::EndPopup();
                }
                ImGui::EndTable();
            }
            

            if (ramp_selected > -1) {
                if (interactive_trial.ramps[ramp_selected].state==ONARENA) {
                    if (ImGui::SliderFloat("Ramp X", &interactive_trial.ramps[ramp_selected].xyz.x, -512, 512)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }

                    if (ImGui::SliderFloat("Ramp Y", &interactive_trial.ramps[ramp_selected].xyz.y, -512, 512)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }

                    f32 object_angle = degrees(interactive_trial.ramps[ramp_selected].rz);
                    if (ImGui::SliderFloat("Ramp Angle", &object_angle, -180, 180)) {
                        interactive_trial.ramps[ramp_selected].rz = radians(object_angle);
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }
                }
            }
            ImGui::Separator();

            
            if (obstacle_selected > -1) {
                {
                    if (interactive_trial.obstacles[obstacle_selected].state==ONARENA) {
                        if (ImGui::SliderFloat("Obstacle X", &interactive_trial.obstacles[obstacle_selected].xyz.x, -512, 512)) {
                            trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                        }

                        if (ImGui::SliderFloat("Obstacle Y", &interactive_trial.obstacles[obstacle_selected].xyz.y, -512, 512)) {
                            trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                        }

                        f32 object_angle = degrees(interactive_trial.obstacles[obstacle_selected].rz);
                        if (ImGui::SliderFloat("Obstacle Angle", &object_angle, -180, 180)) {
                            interactive_trial.ramps[obstacle_selected].rz = radians(object_angle);
                            trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                        }
                    }
                }
            }
            ImGui::Separator();

            if (ball_selected > -1) {
                if (interactive_trial.balls[ball_selected].state==ONRAMP){
                    if (ImGui::SliderFloat("Ball Drop Height", &interactive_trial.balls[ball_selected].xyz.z, 0, 110.05)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }

                    // if (ImGui::Button("Update Drop Height")) {
                    //     exp_curr[selected_trial].balls[ramp_selected].xyz.z = interactive_trial.balls[ramp_selected].xyz.z;
                    // }

                    // if (ImGui::Button("Update Drop Height All")) {
                    //     for (int i = 0; i < exp_curr.size(); i++) {
                    //         exp_curr[i].balls[ramp_selected].xyz.z = interactive_trial.balls[ramp_selected].xyz.z;
                    //     }
                    // }
                } else if (interactive_trial.balls[ball_selected].state==ONARENA) {
                    if (ImGui::SliderFloat("Ball X", &interactive_trial.balls[ball_selected].xyz.x, -512, 512)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }

                    if (ImGui::SliderFloat("Ball Y", &interactive_trial.balls[ball_selected].xyz.y, -512, 512)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }

                    if (ImGui::SliderFloat("Ball Z", &interactive_trial.balls[ball_selected].xyz.z, 0, 200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
                    }
                }
            }

            static char trial_name[32] = ""; 
            if (ImGui::InputText("name", trial_name, 32)) {
                interactive_trial.name = trial_name;
            };
            

            if (ImGui::Button("Update Selected Trial")) {
                exp_curr[selected_trial] = interactive_trial;
            }

            if (ImGui::Button("Create New Trial")) {
                selected_trial++;
                exp_curr.insert(exp_curr.begin() + selected_trial, interactive_trial);
                if (trial_data.which_trial >= selected_trial) {
                    trial_data.which_trial++;
                }
            }

            if (ImGui::Button("Delete Trial")) { 
                exp_curr.erase(exp_curr.begin() + selected_trial);
                selected_trial--;
                if (selected_trial == -1) {
                    selected_trial = 0;
                }
                interactive_trial = exp_curr[selected_trial];
                trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);

                if (selected_trial < trial_data.which_trial) {
                    trial_data.which_trial--;
                }
            }
        
                
            // if (ImGui::Button("Get ramp pose")) {
            //     mju_printMat(&mj_c.d->qpos[ramp_object.mju_id], 1, 7);
            // }

            // if (ImGui::Button(ramp_object.mocap? "Stop mocap": "Start mocap")) {
            //     ramp_object.mocap = !ramp_object.mocap;
            // }


            ImGui::End();
        }

        {
            ImGui::Begin("Network");

            if (ImGui::Button("Connect to Orange"))
            {
                orange_connection = connect_peer(&client, 127, 0, 0, 1, 3333);
            }

            ImGui::End();
        }


        {
            ImGui::Begin("Experiment");

            if (ImGui::Checkbox("Robot Offline", &robot_offline))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++)
                {
                    robot_rig->robots[i].control_state.offline_mode = robot_offline;
                }
            }

            ImGui::Checkbox("Shelter Offline", &shelter_context.offline);

            if (ImGui::Button("Hardware Initiation"))
            {
                if (!robot_activate)
                {
                    robot_activate = true;
                    for (u32 i = 0; i < robot_rig->num_robots; i++)
                    {
                        robot_rig->robots[i].control_state.activate = true;
                        robot_rig->robots[i].queue = new TSQueue<ThreadMessage>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;
                        robot_rig->robots[i].thread = new std::thread(&robot_work, robot_rig, i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }
                }

                for (u32 i = 0; i < robot_rig->num_robots; i++)
                {
                    ThreadMessage action;
                    action = {GoHome, NULL};
                    robot_rig->robots[i].queue->push(action);
                    action = {OpenGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (!shelter_context.offline)
                {
                    if (!shelter_context.network_on)
                    {
                        shelter_context.peer = connect_peer(&client, 192, 168, 20, 40, 7777);
                        std::cout << shelter_context.peer << std::endl;
                        if (shelter_context.peer)
                        {
                            shelter_context.network_on = true;
                        }
                    }
                }
            }

            if (ImGui::Button("Stop All Robots"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++)
                {
                    if (robot_rig->robots[i].control_state.activate)
                    {
                        robot_rig->robots[i].control_state.stop = true;
                        ThreadMessage action;
                        action = {StopJ, NULL};
                        robot_rig->robots[i].queue->push(action);
                    }
                }
            }

            ImGui::SameLine();

            if (ImGui::Button("Start All Robots"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++)
                {
                    if (robot_rig->robots[i].control_state.activate)
                    {
                        robot_rig->robots[i].control_state.stop = false;
                    }
                }
            }

            if (robot_activate)
            {
                if (ImGui::Button(trial_data.activate ? "End Session" : "Start New Session"))
                {
                    if (!trial_data.activate)
                    {
                        trial_data.thread = new std::thread(&robot_manager, &trial_data, std::ref(exp_curr), robot_rig, &shelter_context);
                        trial_data.activate = true;
                        trial_data.which_trial = -1;
                    }
                    else
                    {
                        // end session
                        // put the ramp away
                        trial_data.state = TR_EXIT;
                        trial_data.thread->join();
                        trial_data.activate = false;
                        trial_data.count = 0;
                        trial_data.which_trial = -1;
                        trial_data.state = TR_IDLE;
                    }
                }
            }

            if (trial_data.activate)
            {

                ImGui::Text("Number of balls fetched: %d.", trial_data.count);

                if (trial_data.state == TR_IDLE)
                {
                    if (ImGui::Button("Start"))
                    {
                        trial_data.state = TR_WAIT_RAT_FETCH;
                    }
                }

                if (trial_data.state == TR_WAIT_OPEN_DOOR) {
                    if (ImGui::Button("Open Door"))
                    {
                        trial_data.state = TR_OPEN_DOOR;
                    }
                }

                if (trial_data.state == TR_WAIT_BALL_TRIGGER)
                {
                    if (ImGui::Button("Drop Ball"))
                    {
                        trial_data.state = TR_BALL_DROP;
                    }
                }

                if (trial_data.state == TR_WAIT_RAT_FETCH)
                {

                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
                    if (ImGui::Button("Reward/CloseDoor/BallDoorToggle"))
                    {
                        // condition for start new trial is to close the door
                        // TODO: make sure get the state from the door using enet
                        if (!shelter_context.offline)
                        {
                            {
                                ENetPacket *packet = enet_packet_create("reward",
                                                                        strlen("reward") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }

                            if (shelter_context.entry_open)
                            {
                                ENetPacket *packet = enet_packet_create("Close Door",
                                                                        strlen("Close Door") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }

                            {
                                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                        strlen("Ball Door Toggle") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }
                        }

                        if (trial_data.which_trial != -1)
                        {
                            trial_data.count++;
                        }
                        trial_data.state = TR_SELECT_TRIAL;
                    }

                    ImGui::PopStyleColor(1);
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5, 0, 1.0f));

                    if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle"))
                    {
                        // condition for start new trial is to close the door
                        // TODO: make sure get the state from the door using enet
                        // add reward omit
                        if (!shelter_context.offline)
                        {
                            {
                                ENetPacket *packet = enet_packet_create("reward_lit",
                                                                        strlen("reward_lit") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }

                            if (shelter_context.entry_open)
                            {
                                ENetPacket *packet = enet_packet_create("Close Door",
                                                                        strlen("Close Door") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }

                            {
                                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                        strlen("Ball Door Toggle") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }
                        }

                        if (trial_data.which_trial != -1)
                        {
                            trial_data.count++;
                        }
                        trial_data.state = TR_SELECT_TRIAL;
                    }
                    ImGui::PopStyleColor(1);
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.3, 0, 1.0f));

                    if (ImGui::Button("CloseDoor/BallDoorToggle"))
                    {
                        // condition for start new trial is to close the door
                        // TODO: make sure get the state from the door using enet
                        if (!shelter_context.offline)
                        {
                            if (shelter_context.entry_open)
                            {
                                ENetPacket *packet = enet_packet_create("Close Door",
                                                                        strlen("Close Door") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }

                            {
                                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                        strlen("Ball Door Toggle") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }
                        }

                        if (trial_data.which_trial != -1)
                        {
                            trial_data.count++;
                        }
                        trial_data.state = TR_SELECT_TRIAL;
                    }
                    ImGui::PopStyleColor(1);

                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2, 0, 1.0f));
                    if (ImGui::Button("CloseDoor"))
                    {
                        // condition for start new trial is to close the door
                        // TODO: make sure get the state from the door using enet
                        if (!shelter_context.offline)
                        {
                            if (shelter_context.entry_open)
                            {
                                ENetPacket *packet = enet_packet_create("Close Door",
                                                                        strlen("Close Door") + 1,
                                                                        ENET_PACKET_FLAG_RELIABLE);
                                enet_peer_send(shelter_context.peer, 0, packet);
                            }
                        }
                        trial_data.state = TR_SELECT_TRIAL;
                    }
                    ImGui::PopStyleColor(1);

                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
                    if (ImGui::Button("Give Ball"))
                    {
                        trial_data.state = TR_GIVE_BALL;
                    }
                    ImGui::PopStyleColor(1);
                }


                if (trial_data.state == TR_SELECT_TRIAL)
                {
                    if (ImGui::Button("Previous")) {
                        trial_data.which_trial--;
                        if (trial_data.which_trial == -1) {
                            trial_data.which_trial = exp_curr.size()-1;
                        }

                        trial_data.state = TR_START_NEW; 
                    }
                    ImGui::SameLine();


                    if (ImGui::Button("Repeat")) {
                        trial_data.state = TR_START_NEW; 
                    }
                    ImGui::SameLine();

                    if (ImGui::Button("Next")) {
                        trial_data.which_trial++;
                        if (trial_data.which_trial == exp_curr.size()) {
                            trial_data.which_trial = 0;
                        }
                        trial_data.state = TR_START_NEW; 
                    }
                }
            }
            ImGui::End();
        }

        if (shelter_context.network_on)
        {
            ImGui::Begin("Extra Reward");
           
            if (ImGui::Button("Reward"))
            {
                ENetPacket *packet = enet_packet_create("reward",
                                                        strlen("reward") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (ImGui::Button("Reward Little"))
            {
                ENetPacket *packet = enet_packet_create("reward_lit",
                                                        strlen("reward_lit") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            ImGui::End();
        }

        if (shelter_context.network_on)
        {  
            ImGui::Begin("Shelter Control");
            if (ImGui::Button(shelter_context.entry_open ? "Close Door" : "Open Door"))
            {
                if (shelter_context.entry_open)
                {
                    ENetPacket *packet = enet_packet_create("Close Door",
                                                            strlen("Close Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
                else
                {
                    ENetPacket *packet = enet_packet_create("Open Door",
                                                            strlen("Open Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
                shelter_context.entry_open = !shelter_context.entry_open;
            }

            if (ImGui::Button("Ball Door Toggle"))
            {

                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (ImGui::Button("Restart Motors"))
            {
                ENetPacket *packet = enet_packet_create("Restart Motors",
                                                        strlen("Restart Motors") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }


            ImGui::End();
        }


        if (show_debug_window)
        {
            for (int i = 0; i < robot_rig->num_robots; i++)
            {
                ImGui::Begin(robot_rig->robots[i].name);

                ImGui::Checkbox("Offline", &robot_rig->robots[i].control_state.offline_mode);
                if (ImGui::Button(robot_rig->robots[i].control_state.activate ? "Deactivate" : "Activate"))
                {
                    robot_rig->robots[i].control_state.activate = !robot_rig->robots[i].control_state.activate;
                    if (robot_rig->robots[i].control_state.activate)
                    {
                        robot_rig->robots[i].queue = new TSQueue<ThreadMessage>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i * 7;
                        robot_rig->robots[i].thread = new std::thread(&robot_work, robot_rig, i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }
                    else
                    {
                        robot_rig->robots[i].thread->join();
                    }
                }

                if (ImGui::Button("Robot Jnts"))
                {
                    u32 joint_start_pos = i * 7;
                    for (int j = 0; j < 6; j++)
                    {
                        std::cout << joint_position[joint_start_pos + j] << std::endl;
                    }
                }

                if (ImGui::Button("Open gripper"))
                {
                    ThreadMessage action;
                    action = {OpenGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Close gripper"))
                {
                    ThreadMessage action;
                    action = {CloseGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Go home"))
                {
                    ThreadMessage action;
                    action = {GoHome, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab ball"))
                {
                    ThreadMessage action;
                    action = {GrabBall, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Give ball"))
                {
                    ThreadMessage action;
                    action = {GiveBall, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Drop ball"))
                {
                    ThreadMessage action;
                    action = {DropBall, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab ramp floor"))
                {
                    ThreadMessage action;
                    action = {GrabObjectFloor, &robot_rig->ramps[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Place ramp at"))
                {
                    ThreadMessage action;
                    action = {PlaceObjectAt, &robot_rig->ramps[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Grab obstacle floor"))
                {
                    ThreadMessage action;
                    action = {GrabObjectFloor, &robot_rig->obstacles[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Place obstacle at"))
                {
                    ThreadMessage action;
                    action = {PlaceObjectAt, &robot_rig->obstacles[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Place ball ramp"))
                {
                    ThreadMessage action;
                    action = {PlaceBallRamp, &robot_rig->balls[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Drop ball"))
                {
                    ThreadMessage action;
                    action = {DropBall, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Put ramp floor"))
                {
                    ThreadMessage action;
                    action = {PutObjectFloor, &robot_rig->ramps[i]};
                    robot_rig->robots[i].queue->push(action);
                }

                if (ImGui::Button("Get pose"))
                {
                    ThreadMessage action;
                    action = {GetPose, NULL};
                    robot_rig->robots[i].queue->push(action);
                }

                ImGui::End();
            }

            {
                ImGui::Begin("Simpleshelter");
                if (ImGui::Button(shelter_context.network_on ? "Connected" : "Connect"))
                {
                    shelter_context.peer = connect_peer(&client, 192, 168, 20, 40, 7777);
                    std::cout << shelter_context.peer << std::endl;
                    if (shelter_context.peer)
                    {
                        shelter_context.network_on = true;
                    }
                }

                if (ImGui::Button("Reward"))
                {
                    ENetPacket *packet = enet_packet_create("reward",
                                                            strlen("reward") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

                if (ImGui::Button("Reward Little"))
                {
                    ENetPacket *packet = enet_packet_create("reward_lit",
                                                            strlen("reward_lit") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

                if (ImGui::Button(shelter_context.entry_open ? "Close Door" : "Open Door"))
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                    else
                    {
                        ENetPacket *packet = enet_packet_create("Open Door",
                                                                strlen("Open Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                    shelter_context.entry_open = !shelter_context.entry_open;
                }

                if (ImGui::Button("Ball Door Toggle"))
                {

                    ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                            strlen("Ball Door Toggle") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

                if (ImGui::Button("Restart Motors"))
                {
                    ENetPacket *packet = enet_packet_create("Restart Motors",
                                                            strlen("Restart Motors") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }

                ImGui::End();

            }
        }

        render_a_frame(window);
    }

    if (trial_data.activate)
    {
        trial_data.activate = false;
        trial_data.thread->join();
    }

    for (u32 i = 0; i < robot_rig->num_robots; i++)
    {
        if (robot_rig->robots[i].control_state.activate)
        {
            robot_rig->robots[i].control_state.activate = false;
            robot_rig->robots[i].thread->join();
        }
    }

    gx_cleanup(window);
    return 0;
}