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
#include "js_helper.h"
#include "robot_base.h"
#include "robot_thread.h"
#include "network.h"
#include "shelter_thread.h"
#include <random>


// A nice way of printing out the system time
std::string CurrentTimeStr()
{
    time_t now = time(NULL);
    return std::string(ctime(&now));
}
#define CURRENT_TIME_STR CurrentTimeStr().c_str()


// Main code
int main(int argc, const char** argv)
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

    // for shelter
    ShelterState shelter_state;
    std::thread shelter_thread;
    TSQueue<int> shelter_queue;
    bool show_shelter_calib_controls = false;
    std::vector<int> calib_delay_input;
    std::vector<float> calib_water_output;
    int temp_calib_delay_input = 110;
    int desired_delay_ms = 125;
    int suggested_delay_ms=125;
    int desired_reward_ul = 4;
    float temp_calib_water_output = 1.25;
    float temp_desired_reward;
    const int NUM_TEST_REWARDS = 200;

    // for joystick
    JoystickState js_state;
    js_state.port_fd = open(JS_PORT, O_NONBLOCK);
    if(js_state.port_fd != -1)
    {
        js_state.is_connected = true;
    }
    else
    {
        js_state.is_connected = false;
    }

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

    
    // sets up the rig but DOES NOT connect to anything
    RobotRig* robot_rig = (RobotRig *)malloc(sizeof(robot_rig));
    initialize_robot_rig_2w330(robot_rig);              
    load_robot_configs(robot_rig, "config/2w330_robots");
    int id_robot_for_jog=0;

    Curriculum exp_curr;
    float task_radius = 0.3;
    std::string curriculum_file = "config/experiment_curriculum/exp_run2edge.json";
    load_run2edge(curriculum_file, &exp_curr);
    exp_curr.current_trial_idx = 0;
    exp_curr.current_robot_idx = exp_curr.trials[exp_curr.current_trial_idx].robot_id;
    exp_curr.prev_robot_idx = -1;
    
    std::string trial_info;
    std::string reward_info;

    Ball balls[2];
    // initialize_balls(balls, &mj_c);

    TrialData trial_data;
    bool show_debug_window = false;
    bool robot_offline = false;
    bool robot_dashboard_active = false;
    bool robot_activate = false;

    ImGuiIO &io = ImGui::GetIO();
    (void)io;

    f32 last_time = tick();
    f32 current_time = tick();

    while (!glfwWindowShouldClose(window->render_target))
    {

        //networking 
        current_time = tick();
        // Handle All Incoming Packets and Send any enqued packets, does this need to be on another thread?
        service_network(&client, current_time - last_time, [&](const ENetEvent &evnt) {
            switch (evnt.type)
                {
                //New connection request or an existing peer accepted our connection request
                case ENET_EVENT_TYPE_CONNECT:
                    {
                        if (evnt.peer == orange_connection)
                        {
                            printf("Network: Successfully connected to Orange! \n");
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
                        auto enet_scene = FetchGame::GetScene(buffer_pointer);
                        auto enet_ramp = enet_scene->ramp();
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
                        printf("Network: Server has disconnected!");
                    }
                    break;
                } });

        step_mujoco(&mj_c);
        sceneBuffer.Bind();
        mujoco_update_render_scene(&mj_c, viewport);
        sceneBuffer.Unbind();
        create_new_frame();
        
        //dock:scene
        {
            ImGui::Begin("Scene");
            ImGui::BeginChild("GameRender");			
            float width = ImGui::GetContentRegionAvail().x;
            float height = ImGui::GetContentRegionAvail().y;

            ImGui::ImageButton(
                (ImTextureID)sceneBuffer.getFrameTexture(), 
                ImGui::GetContentRegionAvail(), 
                ImVec2(0, 1), 
                ImVec2(1, 0)
            );

            static ImVec2 scrolling(0.0f, 0.0f);
            ImVec2 canvas_p0 = ImGui::GetCursorScreenPos();      // ImDrawList API uses screen coordinates!

            const bool is_hovered = ImGui::IsItemHovered(); // Hovered
            const bool is_active = ImGui::IsItemActive();   // Held
            const ImVec2 origin(canvas_p0.x + scrolling.x, canvas_p0.y + scrolling.y); // Lock scrolled origin
            const ImVec2 mouse_pos_in_canvas(io.MousePos.x - origin.x, io.MousePos.y - origin.y);
            ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);

            if (is_hovered)
            {
                ImVec2 drag_delta_right = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
                mjv_moveCamera(mj_c.m, mjMOUSE_MOVE_H, 5 * sign(drag_delta_right.x)/height, 5 * sign(drag_delta_right.y)/height, &mj_c.scn, &mj_c.cam);

                ImVec2 drag_delta_left = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
                mjv_moveCamera(mj_c.m, mjMOUSE_ROTATE_H, 5 * sign(drag_delta_left.x)/height, 5 * sign(drag_delta_left.y)/height, &mj_c.scn, &mj_c.cam);

                float wheel = ImGui::GetIO().MouseWheel;
                if (wheel) {
                    mjv_moveCamera(mj_c.m, mjMOUSE_ZOOM, 0, wheel/10.0, &mj_c.scn, &mj_c.cam);
                }
            }

            ImGui::EndChild();
            ImGui::End();
        }

        // dock:robot control + app average
        {
            if (ImGui::Begin("Robot Control")){
                ImGui::Text("application average %.3f ms/frame (%.1f FPS)", 1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);
            }

            ImGui::Checkbox("show debug Window", &show_debug_window);      // Edit bools storing our window open/close state            
            ImGui::End();
        }

        // dock:initial setup
        {
            ImGui::Begin("Initial setup");

            // check if to connect in offline mode
            if (ImGui::Checkbox("Offline", &robot_offline))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    robot_rig->robots[i].control_state.offline_mode = robot_offline;
                    robot_rig->dashboards[i].offline_mode = robot_offline;
                }
            }
            

            if (ImGui::Button("hardware Initiation")) 
            {
                
                //dashboards
                if(!robot_dashboard_active)
                {
                    for(u32 i = 0; i < robot_rig->num_dashboards; i++)
                    {
                        // connect to dashboard
                        robot_rig->dashboards[i].offline_client->connect();
                        if(robot_rig->dashboards[i].offline_client->isConnected())
                        {
                            robot_rig->dashboards[i].is_connected_offline = true;
                            std::cout << "connected to " << robot_rig->dashboards[i].name << "'s offline dash" << std::endl;
                        }
                        else
                        {
                            robot_rig->dashboards[i].is_connected_offline = false;
                            std::cerr << "cannot connect to " << robot_rig->dashboards[i].name << "'s offline dash" << std::endl;
                        }
                        
                        // if dash is in remote control mode
                        if(robot_rig->dashboards[i].offline_client->isInRemoteControl())
                        {
                            // reset sequence -- may not need all of this!
                            std::cout << "for "<< robot_rig->dashboards[i].name << " : close popup's, unlock stops, power on, release brakes" << std::endl;
                            robot_rig->dashboards[i].offline_client->closeSafetyPopup();
                            robot_rig->dashboards[i].offline_client->unlockProtectiveStop();
                            robot_rig->dashboards[i].offline_client->powerOn();
                            robot_rig->dashboards[i].offline_client->brakeRelease();
                            std::cout << robot_rig->dashboards[i].name << " is ready to be activated" << std::endl;

                        }
                        
                        // repeat above for real robots with conditional check
                        if(!robot_rig->robots[i].control_state.offline_mode)
                        {
                            robot_rig->dashboards[i].client->connect();
                            if(robot_rig->dashboards[i].client->isConnected())
                            {
                                robot_rig->dashboards[i].is_connected = true;
                                std::cout << "connected to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;
                            }
                            else
                            {
                                robot_rig->dashboards[i].is_connected = false;
                                std::cerr << "cannot connect to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;
                            }
                            
                            // if dash is in remote control mode
                            if(robot_rig->dashboards[i].client->isInRemoteControl())
                            {
                                // reset sequence -- may not need all of this!
                                std::cout << "for "<< robot_rig->dashboards[i].name << " : close popup's, unlock stops, power on, release brakes" << std::endl;
                                robot_rig->dashboards[i].client->closeSafetyPopup();
                                robot_rig->dashboards[i].client->unlockProtectiveStop();
                                robot_rig->dashboards[i].client->powerOn();
                                robot_rig->dashboards[i].client->brakeRelease();
                                std::cout << robot_rig->dashboards[i].name << " is ready to be activated" << std::endl;

                            }
                        }

                    }

                } //dashboard

                //robots
                if (!robot_activate) 
                {
                    robot_activate = true;
                    for (u32 i = 0; i < robot_rig->num_robots; i++) 
                    {
                        robot_rig->robots[i].control_state.activate = true;
                        robot_rig->robots[i].queue = new TSQueue<int>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i*7;
                        for (u32 j = 0; j < 6; j++) {
                            joint_position[joint_start_pos + j] = neutral_j[j];
                        }
                        robot_rig->robots[i].thread = new std::thread(&robot_work, &robot_rig->robots[i], i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos], &balls);
                    
                        // Check if the thread is active
                        if (robot_rig->robots[i].thread->joinable()) 
                        {
                            robot_rig->robots[i].thread_running=true;
                        } 
                        else 
                        {
                            robot_rig->robots[i].thread_running=true;
                        }
                    }
                }

                // initiation sequence
                for (u32 i = 0; i < robot_rig->num_robots; i++) {                    
                    robot_rig->robots[i].queue->push(OpenGripper); 
                    robot_rig->robots[i].queue->push(GoNeutral);
                    robot_rig->robots[i].queue->push(CloseGripper);
                }
                if (!robot_offline) {
                    // TODO : add code for shelter start if all hardware initiated                    
                }
            }

            // TODO -- need stop/start commands?
            if (ImGui::Button("stop all Robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].control_state.activate) {
                        robot_rig->robots[i].control_state.stop = true;
                        robot_rig->robots[i].queue->push(StopJ);
                    }                    
                }
            }

            ImGui::SameLine();

            if (ImGui::Button("start all robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].control_state.activate) {
                        robot_rig->robots[i].control_state.stop = false;
                    }                    
                }
            }

            if (ImGui::Button(shelter_state.activate ? "disconnect shelter ": "connect shelter"))
            {
                
                if (!shelter_state.activate) 
                {
                    shelter_thread = std::thread(&shelter_process, &shelter_state, &shelter_queue);
                    sleep(1);
  
                    //if shelter was not connected, cleanup
                    if(shelter_state.activate==false)
                    {
                        shelter_thread.join();    
                    }
                    else
                    {
                        //initialization sequece for shelter
                        shelter_queue.push(OpenDoor); 
                        shelter_state.door_open=true;  
                    }
                } 
                else 
                {
                    shelter_state.activate = false;
                    shelter_thread.join();
                }
            }

            // query for joystick -- TODO display joystick status
            if(js_state.is_connected)
            {
                
                while (read (js_state.port_fd, &js_state.evt, sizeof(js_state.evt)) > 0) {
                    
                    if(js_state.evt.type == JS_EVENT_BUTTON)
                    {
                        switch (js_state.evt.number)
                        {
                        case 0:
                            if(js_state.evt.value == 1)
                            {
                                js_state.evt_name = "last event: reward button" ;
                                if(shelter_state.activate)
                                {
                                    shelter_queue.push(GiveReward);
                                }
                            } 
                            break;
                        
                        case 1:
                            if(js_state.evt.value == 1)
                            {
                                js_state.evt_name = "last event: door button" ;
                                if(shelter_state.activate)
                                {
                                    shelter_queue.push(ToggleDoor);
                                }
                            }
                            break;
                        
                        default:
                            break;
                        }
                    }
                }
            }
        

            // TRIAL ABSTRACTION + STATE MACHINE

            // if (robot_activate && shelter_context.network_on) {
            //
            //     if (ImGui::Button(trial_data.activate ? "End Session": "Start New Session")) {
            //         if (!trial_data.activate) {
            //             trial_data.thread = new std::thread(&robot_manager, &trial_data, &exp_curr, robot_rig, ramps, robot_tcp, &shelter_context);
            //             trial_data.activate = true;
            //             trial_data.which_trial = -1;                        
            //         } else {
            //             // end session
            //             // put the ramp away
            //             trial_data.state = TR_EXIT;
            //             trial_data.thread->join();                        
            //             trial_data.activate = false;
            //             trial_data.count_succ = 0;
            //             trial_data.count_fail = 0;
            //             trial_data.which_trial = -1;
            //             trial_data.state = TR_IDLE;
            //         }
            //     }
            // }

            // if (trial_data.activate)
            // {

            //     ImGui::Text("Success: %d, Fail: %d", trial_data.count_succ, trial_data.count_fail);
                
            //     if (trial_data.state == TR_IDLE) {
            //         if (ImGui::Button("Start")) {
            //             trial_data.state = TR_WAIT_RAT_FETCH_S;
            //         }
            //     }
            
            //     if (trial_data.state == TR_WAIT_BALL_TRIGGER) {
            //         if (ImGui::Button("Drop Ball")) {
            //             if (trial_data.state == TR_WAIT_BALL_TRIGGER) {
            //                 trial_data.state = TR_BALL_DROP;
            //             }
            //         }
            //     }
                
            //     if (trial_data.state == TR_WAIT_RAT_FETCH_S) {
            //         ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
            //         if (ImGui::Button("Reward/CloseDoor/BallDoorToggle")) {
            //             // condition for start new trial is to close the door
            //             // TODO: make sure get the state from the door using enet 
            //             {
            //                 ENetPacket *packet = enet_packet_create("reward",
            //                                                         strlen("reward") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }

            //             if (shelter_context.entry_open)
            //             {
            //                 ENetPacket *packet = enet_packet_create("Close Door",
            //                                                         strlen("Close Door") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }

            //             {
            //                 ENetPacket *packet = enet_packet_create("Ball Door Toggle",
            //                                                         strlen("Ball Door Toggle") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }
            //             if (trial_data.which_trial != -1) {
            //                 trial_data.count_succ++;
            //             }
            //             trial_data.state = TR_START_NEW;
            //         }
            //         ImGui::PopStyleColor(1);
            //         ImGui::SameLine();

            //         ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
            //         if (ImGui::Button("Give Ball")) {
            //             trial_data.state = TR_GIVE_BALL;
            //         }
            //         ImGui::PopStyleColor(1);
            //     }

            //     if (trial_data.state == TR_WAIT_RAT_FETCH_F) {
            //         ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
            //         if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle")) {
            //             // condition for start new trial is to close the door
            //             // TODO: make sure get the state from the door using enet 
            //             {
            //                 ENetPacket *packet = enet_packet_create("reward_lit",
            //                                                         strlen("reward_lit") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }

            //             if (shelter_context.entry_open)
            //             {
            //                 ENetPacket *packet = enet_packet_create("Close Door",
            //                                                         strlen("Close Door") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }

            //             {
            //                 ENetPacket *packet = enet_packet_create("Ball Door Toggle",
            //                                                         strlen("Ball Door Toggle") + 1,
            //                                                         ENET_PACKET_FLAG_RELIABLE);
            //                 enet_peer_send(shelter_context.peer, 0, packet);
            //             }

            //             if (trial_data.which_trial != -1) {
            //                 trial_data.count_fail++;
            //             }
            //             trial_data.state = TR_START_NEW;
            //         }
            //         ImGui::PopStyleColor(1);
            //         ImGui::SameLine();

            //         ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
            //         if (ImGui::Button("Give Ball")) {
            //             trial_data.state = TR_GIVE_BALL;
            //         }
            //         ImGui::PopStyleColor(1);
            //     }

            // }
           
            ImGui::End();
        }

        // dock:experiment control
        {

            ImGui::Begin("Experiment");
            
            if(ImGui::Button("get balls"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    //  go to neutral position, open gripper, go to pick top, descend, close gripper, go to pick top, go to neutral
                    robot_rig->robots[i].queue->push(GoNeutral);                    
                    robot_rig->robots[i].queue->push(OpenGripper);
                    robot_rig->robots[i].queue->push(GoPickTop);
                    robot_rig->robots[i].queue->push(DescendToPick); // this method also closes gripper               
                    // robot_rig->robots[i].queue->push(CloseGripper); 
                    sleep(0.5);                   
                    robot_rig->robots[i].queue->push(GoPickTop);
                    robot_rig->robots[i].queue->push(GoNeutral);

                }
            }

            // current trial TODO
    
            // execute trial
            trial_info = "click to execute trial no: " 
                                            + std::to_string(exp_curr.current_trial_idx) + " : "
                                            + std::to_string(exp_curr.angle_list[exp_curr.current_trial_idx]) + "deg, with " 
                                            + robot_rig->robots[exp_curr.current_robot_idx].name;   

            if(ImGui::Button(trial_info.c_str()))
            {
                 
                // if not first trial, the cleanup from last trial
                if(exp_curr.current_trial_idx>0)
                {
                    // update ball position
                    balls[0].rig_position.x = task_radius * exp_curr.trials[exp_curr.current_trial_idx-1].ball_xy.x; 
                    balls[0].rig_position.y = task_radius * exp_curr.trials[exp_curr.current_trial_idx-1].ball_xy.y;  
                    
                    // previous robot go pick the ball                    
                    robot_rig->robots[exp_curr.prev_robot_idx].queue->push(GoNeutral);
                    robot_rig->robots[exp_curr.prev_robot_idx].queue->push(OpenGripper);
                    robot_rig->robots[exp_curr.prev_robot_idx].target_robot_pose_info.tcp_wrt_rig_pick[0] = balls[0].rig_position.x;
                    robot_rig->robots[exp_curr.prev_robot_idx].target_robot_pose_info.tcp_wrt_rig_pick[1] = balls[0].rig_position.y;
                    std::cout<< robot_rig->robots[exp_curr.prev_robot_idx].name <<" going to pick ball at x = " << balls[0].rig_position.x << ", y = " << balls[0].rig_position.y << std::endl;
                    
                    robot_rig->robots[exp_curr.prev_robot_idx].queue->push(GoPick);     // this method also does delayed pick  
                    // robot_rig->robots[exp_curr.prev_robot_idx].queue->push(CloseGripper);
                    robot_rig->robots[exp_curr.prev_robot_idx].queue->push(GoNeutral);              
                }
                
                                             
                // fold the inactive robot (=1-current_robot)
                robot_rig->robots[1-exp_curr.current_robot_idx].queue->push(GoFold);

                // execute the current robot
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(GoNeutral);
                // update ball position
                balls[0].rig_position.x = task_radius * exp_curr.trials[exp_curr.current_trial_idx].ball_xy.x; 
                balls[0].rig_position.y = task_radius * exp_curr.trials[exp_curr.current_trial_idx].ball_xy.y;  
                std::cout<<robot_rig->robots[exp_curr.current_robot_idx].name << " going to place ball at x = " << balls[0].rig_position.x << ", y = " << balls[0].rig_position.y << std::endl;
                // go place the ball
                robot_rig->robots[exp_curr.current_robot_idx].target_robot_pose_info.tcp_wrt_rig_place[0] = balls[0].rig_position.x;
                robot_rig->robots[exp_curr.current_robot_idx].target_robot_pose_info.tcp_wrt_rig_place[1] = balls[0].rig_position.y;
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(GoPlace);
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(OpenGripper);                    
                // go to neutral and fold
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(GoNeutral);
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(CloseGripper);                    
                robot_rig->robots[exp_curr.current_robot_idx].queue->push(GoFold);

                
                // update counters/robots for next trial 
                // TODO -- bake this in to curriculum generation         
                exp_curr.prev_robot_idx = exp_curr.current_robot_idx;
                exp_curr.current_trial_idx++;                
                if(exp_curr.trials[exp_curr.current_trial_idx].robot_id<0) // if next angle is 0, use the same robot
                    exp_curr.current_robot_idx = exp_curr.current_robot_idx;                    
                else                                                       // update based on the next robot id
                    exp_curr.current_robot_idx = exp_curr.trials[exp_curr.current_trial_idx].robot_id;
                
       
            }


            // reward
            if(shelter_state.activate)
            {
                reward_info  =  "reward; " + std::to_string(shelter_state.num_rewards) + " given already";  
                ImGui::PushItemWidth(80);
                if (ImGui::Button(reward_info.c_str()))
                {
                    shelter_queue.push(GiveReward);                
                }

                // toggle door
                if (ImGui::Button("door -- toggle"))
                {
                    shelter_queue.push(ToggleDoor);                
                }

            }                                
            ImGui::End();
        }

        // dock:robot common controls
        {
            ImGui::Begin("robot common controls");
            
            if(ImGui::Button("both2 home"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(GoHome);
                }
            }

            if(ImGui::Button("both2 neutral"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(GoNeutral);
                }
            }

            if(ImGui::Button("both2 folded"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(GoFold);
                }
            }

            if(ImGui::Button("both2 open gripper"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(OpenGripper);
                }
            }

            if(ImGui::Button("both2 close gripper"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(CloseGripper);
                }
            }

            if(ImGui::Button("both2 reacquire balls"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    robot_rig->robots[i].queue->push(DescendToReacquireBall);

                    //descend to close to table

                    //open gripper
                }
            }

            ImGui::End();
        }
        
        // // Code for Motion capture
        // if (ramp_object.mocap) {
        //     mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
        //     vec3 rig2mujoco_tv = {0, 0, 457.468};
        //     vec3 mujoco_ramp_loc = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, ramp_object.pos);
            
        //     mj_c.d->mocap_pos[0] = mujoco_ramp_loc.x / 1000;
        //     mj_c.d->mocap_pos[1] = mujoco_ramp_loc.y / 1000;
        //     mj_c.d->mocap_pos[2] = mujoco_ramp_loc.z / 1000;

        //     mjtNum z_axis[3] = {0, 0, 1};
        //     mju_axisAngle2Quat(mj_c.d->mocap_quat, z_axis, ramp_object.orien - 3.14159);
        // }


        if (show_debug_window) {

            // experiment debug
            ImGui::Begin("Debug Experiment");

            ImGui::SliderFloat("arc radius", &task_radius, 0.1, 0.4);
            
            for (int i = 0; i < exp_curr.num_angles; i++)
            {
                std::string btn_angle_name = std::to_string(exp_curr.angles[i]);
                if(ImGui::Button(btn_angle_name.c_str()))
                {
                    balls[0].rig_position.x = task_radius * exp_curr.ball_x_source[i];
                    balls[0].rig_position.y = task_radius * exp_curr.ball_y_source[i];
                    std::cout << "ball position set to x = " << balls[0].rig_position.x << ", y = " << balls[0].rig_position.y << std::endl;
                }
                ImGui::SameLine(0.0f,5.0f);
            }
            ImGui::NewLine();
            
            ImGui::End();
            // robot debug windows    
            for (u32 i = 0; i < robot_rig->num_robots; i++) {
                ImGui::Begin(robot_rig->robots[i].name);
                
                ImGui::Checkbox("Offline", &robot_rig->robots[i].control_state.offline_mode);
                if (ImGui::Button(robot_rig->robots[i].control_state.activate ? "Deactivate": "Activate"))
                {
                    robot_rig->robots[i].control_state.activate = !robot_rig->robots[i].control_state.activate;
                    if (robot_rig->robots[i].control_state.activate) 
                    {
                        robot_rig->robots[i].queue = new TSQueue<int>;
                        u32 joint_start_pos = i * 7;
                        u32 actuator_velocity_pos = 6 + i*7;
                        robot_rig->robots[i].thread = new std::thread(&robot_work, &robot_rig->robots[i], i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos],&balls);

                        // Check if the thread is active
                        if (robot_rig->robots[i].thread->joinable()) 
                        {
                            robot_rig->robots[i].thread_running=true;
                        } 
                        else 
                        {
                            robot_rig->robots[i].thread_running=true;
                        }
                    } 
                    else 
                    {
                        robot_rig->robots[i].thread->join();
                        robot_rig->robots[i].thread_running=false;
                    }
                }

                // Check if the thread is active
                if (robot_rig->robots[i].thread_running) 
                {
                    robot_rig->robots[i].thread_running=robot_rig->robots[i].thread->joinable();
                    
                    if(!robot_rig->robots[i].thread_running)
                    {
                        robot_rig->robots[i].thread_running=false;
                    }
                    
                } 
                ImGui::Text("Thread is active: %s", robot_rig->robots[i].thread_running ? "true" : "false");

                if (ImGui::Button("Connect to dash"))
                {
                    
                    if(!robot_rig->dashboards[i].is_connected_offline)
                    {
                        // connect to dashboard
                        robot_rig->dashboards[i].offline_client->connect();
                        if(robot_rig->dashboards[i].offline_client->isConnected())
                        {
                            robot_rig->dashboards[i].is_connected_offline = true;
                            std::cout << "connected to " << robot_rig->dashboards[i].name << "'s offline dash" << std::endl;
                        }
                        else
                        {
                            robot_rig->dashboards[i].is_connected_offline = false;
                            std::cerr << "cannot connect to " << robot_rig->dashboards[i].name << "'s offline dash" << std::endl;                        
                        }
                            
                    }  
                    else
                    {   
                        std::cout << "already connected to " << robot_rig->dashboards[i].name << "'s offline dash" << std::endl;
                    }                      
                    // repeat with conditional checks for real robots
                    if(!robot_rig->robots[i].control_state.offline_mode)
                    {
                        if(!robot_rig->dashboards[i].is_connected)
                        {
                            // connect to dashboard
                            robot_rig->dashboards[i].client->connect();
                            if(robot_rig->dashboards[i].client->isConnected())
                            {
                                robot_rig->dashboards[i].is_connected = true;
                                std::cout << "connected to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;
                            }
                            else
                            {
                                robot_rig->dashboards[i].is_connected = false;
                                std::cerr << "cannot connect to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;                        
                            }
                                
                        }  
                        else
                        {   
                            std::cout << "already connected to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;
                        }
                    }
                }
                if (ImGui::Button("Clear safety stops"))
                {
                    // if dash is in remote control mode
                    if(robot_rig->dashboards[i].offline_client->isInRemoteControl() && robot_rig->dashboards[i].is_connected_offline)
                    {
                        // reset sequence -- may not need all of this!
                        std::cout << "for "<< robot_rig->dashboards[i].name << " (offline): close popup's, unlock stops, power on, release brakes" << std::endl;
                        robot_rig->dashboards[i].offline_client->closeSafetyPopup();
                        robot_rig->dashboards[i].offline_client->unlockProtectiveStop();
                        robot_rig->dashboards[i].offline_client->powerOn();
                        robot_rig->dashboards[i].offline_client->brakeRelease();
                        std::cout << robot_rig->dashboards[i].name << " (offline) is ready to be activated" << std::endl;

                    }

                    // repeat with conditional checks for real robots
                    if(!robot_rig->robots[i].control_state.offline_mode)
                    {
                        if(robot_rig->dashboards[i].client->isInRemoteControl() && robot_rig->dashboards[i].is_connected)
                        {
                            // reset sequence -- may not need all of this!
                            std::cout << "for "<< robot_rig->dashboards[i].name << " (actual): close popup's, unlock stops, power on, release brakes" << std::endl;
                            robot_rig->dashboards[i].client->closeSafetyPopup();
                            robot_rig->dashboards[i].client->unlockProtectiveStop();
                            robot_rig->dashboards[i].client->powerOn();
                            robot_rig->dashboards[i].client->brakeRelease();
                            std::cout << robot_rig->dashboards[i].name << " (actual) is ready to be activated" << std::endl;

                        }
                    }
                }
                if (ImGui::Button("Open gripper"))
                {
                    robot_rig->robots[i].queue->push(OpenGripper);
                }
                if (ImGui::Button("Close gripper"))
                {
                    robot_rig->robots[i].queue->push(CloseGripper);
                }
                if (ImGui::Button("Go2 home")) 
                {
                    robot_rig->robots[i].queue->push(GoHome);
                }
                if (ImGui::Button("Go2 neutral")) 
                {
                    robot_rig->robots[i].queue->push(GoNeutral);
                }
                if (ImGui::Button("Go2 folded")) 
                {
                    robot_rig->robots[i].queue->push(GoFold);
                }
                if (ImGui::Button("Go2 pick top")) 
                {
                    robot_rig->robots[i].queue->push(GoPickTop);
                }              
            
                ImGui::End();
            }

            // shelter debug
            ImGui::Begin("Shelter");            
            if (ImGui::Button(shelter_state.activate ? "deactivate": "activate"))
            {
                
                if (!shelter_state.activate) 
                {
                    shelter_thread = std::thread(&shelter_process, &shelter_state, &shelter_queue);
                    sleep(1);
  
                    //if shelter was not connected, cleanup
                    if(shelter_state.activate==false)
                    {
                        shelter_thread.join();    
                    }
                    else
                    {
                        //initialization sequece for shelter
                        shelter_queue.push(OpenDoor); 
                        shelter_state.door_open=true;  
                    }
                } 
                else 
                {
                    shelter_state.activate = false;
                    shelter_thread.join();
                }
            }

            ImGui::SameLine(0.0f,10.0f);
            if(ImGui::Checkbox("show calib controls", &show_shelter_calib_controls)){
                calib_delay_input.clear();
                calib_water_output.clear();
                std::cout<< "cleared calibration data" << std::endl;
            }

            // show shelter controls if the shelter is connected
            if(shelter_state.activate){
                ImGui::Text("shelter activated");
        
                // should move this to experiment
                ImGui::Text("REWARDS : %d given already", shelter_state.num_rewards);
                ImGui::PushItemWidth(80);
                if (ImGui::Button("Default"))
                {
                    shelter_queue.push(GiveReward);                
                }
                ImGui::SameLine(0.0f,10.0f);
                ImGui::PushItemWidth(80);  
                std::string rew_mul1 = std::to_string(shelter_state.reward_multipliers[0]) + " X";              
                if (ImGui::Button(rew_mul1.c_str()))
                {
                    shelter_queue.push(GiveReward_Mult1);                
                }const int NUM_TEST_REWARDS = 200;
                ImGui::SameLine(0.0f,10.0f);
                ImGui::PushItemWidth(80);        
                std::string rew_mul2 = std::to_string(shelter_state.reward_multipliers[1]) + " X";                      
                if (ImGui::Button(rew_mul2.c_str()))
                {
                    shelter_queue.push(GiveReward_Mult2);                
                }
                ImGui::SameLine(0.0f,10.0f);
                ImGui::PushItemWidth(80);         
                std::string rew_mul3 = std::to_string(shelter_state.reward_multipliers[2]) + " X";       
                if (ImGui::Button(rew_mul3.c_str()))
                {
                    shelter_queue.push(GiveReward_Mult3);                
                }


                // toggle button TODO: show dynamically state of the door
                // one way would be to always open at the start of shelter activation and u
                if (ImGui::Button("toggle door"))
                {
                    shelter_queue.push(ToggleDoor);                
                }

                if (ImGui::Button("Flush Ports"))
                {
                    shelter_queue.push(FlushPorts);
                }

                if (ImGui::Button("Open Ports"))
                {
                    shelter_queue.push(OpenPorts);
                }

                if (ImGui::Button("Close Ports"))
                {
                    shelter_queue.push(ClosePorts);
                }

            }
            else
            {
                ImGui::Text("shelter not connected");
            }

            // calibration controls
            if(shelter_state.activate && show_shelter_calib_controls)
            {

                ImGui::Text("");
                ImGui::Text("calibration controls");
                
                ImGui::Text("");
                ImGui::Text("(1): input: valve delay");
                ImGui::SameLine();
                ImGui::PushItemWidth(150);
                ImGui::InputInt("(ms)", &temp_calib_delay_input );

                ImGui::Text("");
                ImGui::Text("(2): test valve delay");
                ImGui::SameLine();
                if(ImGui::Button("test delay"))
                {
                    if(temp_calib_delay_input > 100)
                    {
                        shelter_state.test_delay_input_ms = temp_calib_delay_input;
                        shelter_queue.push(TestDelayValue);
                    }
                }

                ImGui::Text("");
                ImGui::Text("(3): record water dispensed");                               
                ImGui::SameLine();
                ImGui::PushItemWidth(150);
                ImGui::InputFloat("(ml)", &temp_calib_water_output  );
                
                ImGui::Text("");                
                ImGui::Text("(4): log data point for calib");
                ImGui::SameLine();
                if(ImGui::Button("log data"))
                {

                    calib_delay_input.push_back(temp_calib_delay_input);
                    calib_water_output.push_back(temp_calib_water_output);
                    std::cout<< "Added values to calibration data" << std::endl;
                }
                
                ImGui::Text("");
                ImGui::Text("(5): enter desired reward (ul)");                               
                ImGui::SameLine();
                ImGui::PushItemWidth(150);
                ImGui::InputInt(" ", &desired_reward_ul);
                
                ImGui::Text("");
                ImGui::Text("(6): suggested delay is %d ms", suggested_delay_ms);

                ImGui::Text("");
                ImGui::Text("(7): update delay to (ms)");
                ImGui::SameLine();
                ImGui::InputInt(" (ms) ", &desired_delay_ms);                               
                  
                if(ImGui::Button("update delay"))
                {
                    if(desired_delay_ms > 100)
                    {
                        shelter_state.calibrated_delay_input_ms = desired_delay_ms;
                        shelter_queue.push(UpdateDelayValue);
                    }
                }
                ImGui::Text("");


                // calibration table
                if (ImGui::BeginTable("MyTable", 3)) 
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::Text("delay (ms)");
                    ImGui::TableSetColumnIndex(1);  
                    ImGui::Text("water (ml)");  
                    for (int row = 0; row < calib_delay_input.size(); ++row) 
                    {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        ImGui::Text("%d", calib_delay_input.at(row));
                        ImGui::TableSetColumnIndex(1);
                        ImGui::Text("%f", calib_water_output.at(row));
                    
                    }
                }
                ImGui::EndTable();

                // calibration routine
                if(calib_delay_input.size() > 1)
                {

                    // Calculate means of x and y
                    double meanX = 0.0;
                    double meanY = 0.0;

                    for (size_t i = 0; i < calib_delay_input.size(); ++i) {
                        meanX += calib_delay_input[i];
                        meanY += (calib_water_output[i]);
                    }


                    meanX /= calib_delay_input.size();
                    meanY /= calib_water_output.size();

                    // Calculate slope (m) and intercept (b)
                    double numerator = 0.0;
                    double denominator = 0.0;

                    for (size_t i = 0; i < calib_delay_input.size(); ++i) {
                        numerator += (calib_delay_input[i] - meanX) * (calib_water_output[i] - meanY);
                        denominator += (calib_delay_input[i] - meanX) * (calib_delay_input[i] - meanX);
                    }

                    double m = numerator / denominator;
                    double b = meanY - m * meanX;

                    // Calculate R-squared value
                    double tss = 0.0; // Total sum of squares
                    double rss = 0.0; // Residual sum of squares

                    for (size_t i = 0; i < calib_delay_input.size(); ++i) {
                        double yFit = m * calib_delay_input[i] + b;
                        tss += (calib_water_output[i] - meanY) * (calib_water_output[i] - meanY);
                        rss += (calib_water_output[i] - yFit) * (calib_water_output[i] - yFit);
                    }

                    double rSquared = 1.0 - (rss / tss);

                    // Print the line equation and R-squared value
                    ImGui::Text("water = %f * delay + %f; (r2= %f)", m, b,rSquared);
                    ImGui::Text("delay = %f * water + %f;", 1.0/m, b/m);

                    
                    suggested_delay_ms = (NUM_TEST_REWARDS*desired_reward_ul*0.001 - b)/m;

                }

                //set reward multipliers

            }

            
            ImGui::End();
        

            // joystick debug
            ImGui::Begin("Joystick");        
            if (ImGui::Button(js_state.is_connected ? "joystick : PLUGGED (click to check)" : "joystick : UNPLUGGED (press to connect)")) {
                
                ImGui::SameLine(0.0f,10.0f);
                
                // probably not the best way to do this
                js_state.port_fd = open(JS_PORT, O_NONBLOCK);
                if(js_state.port_fd != -1)
                {
                    js_state.is_connected = true;
                    js_state.evt_name ="last event: connected";
                }
                else
                {
                    js_state.is_connected = false;
                    js_state.evt_name ="last event: disconnected";
                }                    
                           
                // if (js_state.new_evt.type == JS_EVENT_BUTTON) {
                //     ImGui::Text("Button %u is %s", js_state.new_evt.number, js_state.new_evt.value ? "pressed" : "released");
                // } else if (js_state.new_evt.type == JS_EVENT_AXIS) {
                //     ImGui::Text("Axis %u is at position %d", js_state.new_evt.number, js_state.new_evt.value);
                // } else {
                //     ImGui::Text("No event");
                // }
            } 
            ImGui::SameLine(0.0f,10.0f);
            ImGui::Text(js_state.evt_name.c_str());
            ImGui::End();


            // jog control
            ImGui::Begin("jog control");        

            for (u32 i = 0; i < robot_rig->num_robots; i++) {
                if(ImGui::RadioButton(robot_rig->robots[i].name, &id_robot_for_jog, i))
                {
                        std::cout<<"jogging robot : " << robot_rig->robots[id_robot_for_jog].name << std::endl;                
                }

            }

            
            ImGui::Button("  X+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogXPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button("  X- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogXMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f (%1.4f)", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[0], robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_rig[0]); 
            
            ImGui::Button("  Y+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogYPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button("  Y- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogYMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f (%1.4f)", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[1], robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_rig[1]); 
            
            ImGui::Button("  Z+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogZPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button("  Z- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogZMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f (%1.4f)", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[2], robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_rig[2]); 

            ImGui::Button(" RX+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRXPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" RX- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRXMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[3]); 
            
            ImGui::Button(" RY+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRYPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" RY- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRYMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[4]); 
            
            ImGui::Button(" RZ+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRZPlus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" RZ- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogRZMinus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.tcp_wrt_base[5]); 

            ImGui::NewLine();
            ImGui::NewLine();
    

            ImGui::Button(" J1+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ1Plus);
                usleep(1000*100);
            }            
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J1- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ1Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[0]); 

            ImGui::Button(" J2+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ2Plus);
                usleep(1000*100);
            }
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J2- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ2Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[1]); 

            ImGui::Button(" J3+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ3Plus);
                usleep(1000*100);
            }
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J3- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ3Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[2]); 

            ImGui::Button(" J4+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ4Plus);
                usleep(1000*100);
            }
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J4- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ4Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[3]); 

            ImGui::Button(" J5+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ5Plus);
                usleep(1000*100);
            }
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J5- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ5Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[4]); 

            ImGui::Button(" J6+ ");
            if(ImGui::IsItemActive()) 
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ6Plus);
                usleep(1000*100);
            }
            ImGui::SameLine(0.0f,5.0f);
            ImGui::Button(" J6- ");
            if(ImGui::IsItemActive())
            {
                robot_rig->robots[id_robot_for_jog].queue->push(JogJ6Minus);
                usleep(1000*100);            
            }
            ImGui::SameLine(0.0f,1.0f); ImGui::Text("%1.4f", robot_rig->robots[id_robot_for_jog].current_robot_pose_info.joint_position[5]); 
            
            ImGui::End();

        }

        render_a_frame(window);
    }

    for (u32 i = 0; i < robot_rig->num_robots; i++) {
        if (robot_rig->robots[i].control_state.activate) {
            robot_rig->robots[i].control_state.activate = false;
            robot_rig->robots[i].thread->join();
        }
    }

    if (trial_data.activate) {
        trial_data.activate = false;
        trial_data.thread->join();
    }

    gx_cleanup(window);
    return 0;
}