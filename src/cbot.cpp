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
    printf("started cbot\n");

    // for shelter
    ShelterState shelter_state;
    std::thread shelter_thread;
    TSQueue<int> shelter_queue;

    // for joystick
    JoystickState js_state;
    js_state.port_fd = open(JS_PORT, O_NONBLOCK);    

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
    float task_x_shift = 0.0;
    int id_task_x_shift = 0; 
    std::vector<float> list_task_x_shift = {0, -0.05, -0.1, -0.15};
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

                // dock:fsm
        {
            ImGui::Begin("FSM");
            
            switch (trial_data.state)
            {
                case ST_IDLE:
                {
                    ImGui::Text("current state: IDLE");
                    break;               
                }
                case ST_HW_READY:
                {
                    ImGui::Text("current state: HW_READY");
                    break;
                }   
                case ST_TRIAL_READY:
                {
                    ImGui::Text("current state: TRIAL_READY");
                    break;
                }
                case ST_BALL_PLACED:
                {
                    ImGui::Text("current state: BALL_PLACED");
                    break;
                }
                case ST_ANIMAL_IN:
                {
                    ImGui::Text("current state: ANIMAL_IN");
                    break;
                }
                case ST_ANIMAL_OUT:
                {
                    ImGui::Text("current state: ANIMAL_OUT");
                    break;
                }
                case ST_BALL_RETRIEVED:
                {
                    ImGui::Text("current state: BALL_RETRIEVED");
                    break;
                }
                case ST_WAIT_CMD:
                {
                    ImGui::Text("current state: WAIT_CMD");
                    break;
                }  
                case ST_EXIT:
                {
                    ImGui::Text("current state: EXIT");
                    break;
                }                                                           

                default:
                    break;
            }

            switch (trial_data.event)
            {
                case EVT_WAIT4CMD:
                {
                    ImGui::Text("current event: WAIT_4_CMD");
                    break;
                }
                case EVT_GRAB_BALLS:
                {
                    ImGui::Text("current event: GRAB_BALLS");
                    break;
                }
                case EVT_START_SESSION:
                {
                    ImGui::Text("current event: START_SESSION");
                    break;
                }
                case EVT_SETUP_NEW_SCENE:
                {
                    ImGui::Text("current event: SETUP_NEW_SCENE");
                    break;
                }
                case EVT_CLEAR_CURRENT_SCENE:
                {
                    ImGui::Text("current event: CLEAR_CURRENT_SCENE");
                    break;
                }
                case EVT_CLOSE_DOOR:
                {
                    ImGui::Text("current event: CLOSE_DOOR");
                    break;
                }
                case EVT_OPEN_DOOR:
                {
                    ImGui::Text("current event: OPEN_DOOR");
                    break;
                }
                
                default:
                    break;
            }
            ImGui::End();
        }

        // dock:robot control + app average
        {
            if (ImGui::Begin("Robot Control"))
            {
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
                }
            }

   
            if (ImGui::Button("hardware Initiation")) 
            {
                
                //dashboards
                if(!robot_dashboard_active)
                {
                    for(u32 i = 0; i < robot_rig->num_dashboards; i++)
                    {
                        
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
                    }
                }

                // initiation sequence
                for (u32 i = 0; i < robot_rig->num_robots; i++) {                    
                    robot_rig->robots[i].queue->push(OpenGripper); 
                    robot_rig->robots[i].queue->push(GoNeutral);
                    robot_rig->robots[i].queue->push(CloseGripper);
                }
            }

            // TODO -- need stop/start commands?
            if (ImGui::Button("stop all robots")) {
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

            if (robot_activate)
            {
                if (ImGui::Button(trial_data.activate ? "End Session": "Start New Session")) {
                    if (!trial_data.activate) 
                    {
                        trial_data.state = ST_HW_READY;
                        trial_data.event = EVT_START_SESSION;
                        trial_data.thread = new std::thread(&robot_manager, &trial_data, &exp_curr, robot_rig, &balls);
                        trial_data.activate = true;
                        trial_data.which_trial = -1;                        
                    } 
                    else 
                    {
                        // end session
                        trial_data.state = ST_EXIT;
                        trial_data.thread->join();                        
                        trial_data.activate = false;
                        trial_data.count_succ = 0;
                        trial_data.count_fail = 0;
                        trial_data.which_trial = -1;
                        trial_data.state = ST_IDLE;
                    }
                }
            }
                                    
            ImGui::End();
        }



        // dock:experiment control
        {
            
            
            ImGui::Begin("Experiment");

            
            //TODO -- maybe replace with a switch block?
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.9f, 0.1, 0.1, 0.5f));
            if(trial_data.state==ST_HW_READY)
            {
                if(ImGui::Button("Get balls"))
                {
                    trial_data.event = EVT_GRAB_BALLS;                
                }
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1, 0.1, 0.5f));
                ImGui::Text("Get balls");
                ImGui::PopStyleColor(1);
            }

            if(trial_data.state==ST_TRIAL_READY)
            {                
                if(ImGui::Button("Setup new scene"))
                {
                    trial_data.event = EVT_SETUP_NEW_SCENE;        
                }
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1, 0.1, 0.5f));
                ImGui::Text("Setup new scene");
                ImGui::PopStyleColor(1);
            }


            if(trial_data.state==ST_BALL_PLACED)
            {
                if(ImGui::Button("Open door"))
                {
                    trial_data.event = EVT_OPEN_DOOR;
                }
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1, 0.1, 0.5f));
                ImGui::Text("Open door");
                ImGui::PopStyleColor(1);
            }

            if(trial_data.state==ST_ANIMAL_OUT)
            {
                if(ImGui::Button("Close door"))
                {
                    trial_data.event = EVT_CLOSE_DOOR;
                }                
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1, 0.1, 0.5f));
                ImGui::Text("Close door");
                ImGui::PopStyleColor(1);
            }

            if(trial_data.state==ST_ANIMAL_IN)
            {
                if(ImGui::Button("Open door"))
                {
                    trial_data.event = EVT_OPEN_DOOR;
                }
                
                if(ImGui::Button("Clear current scene"))
                {
                    trial_data.event = EVT_CLEAR_CURRENT_SCENE;
                }
            }
            else
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1, 0.1, 0.5f));
                ImGui::Text("Open door");
                ImGui::Text("Clear current scene");
                ImGui::PopStyleColor(1);
            }

             ImGui::PopStyleColor(1);
                                         
            ImGui::End(); //experiment control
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