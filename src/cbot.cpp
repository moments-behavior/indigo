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

                // some means to query of the robot have been setup
                trial_data.state = ST_READY;
                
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
                                    
            ImGui::End();
        }

        // dock:experiment control
        {

            ImGui::Begin("Experiment");

            switch (trial_data.state)
            {
                case ST_START:
                    ImGui::Text("ST_START");        
                    break;
                case ST_READY:
                    ImGui::Text("ST_READY");
                    break;
                case ST_GET_BALLS:
                    ImGui::Text("ST_GET_BALLS");
                    break;
                case ST_PLACE_BALL:
                    ImGui::Text("ST_PLACE_BALL");
                    break;
                case ST_TRIAL_BEGIN:
                    ImGui::Text("ST_TRIAL_BEGIN");
                    break;
                case ST_TRIAL_FINISH:   
                    ImGui::Text("ST_TRIAL_FINISH");
                    break;
                case ST_PICK_BALL:
                    ImGui::Text("ST_PICK_BALL");
                    break;
                default:
                    break;
            }
            
            if(ImGui::Button("get balls"))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) 
                {
                    //  go to neutral position, open gripper, go to pick top, descend, close gripper, go to pick top, go to neutral
                    robot_rig->robots[i].queue->push(GoNeutral);                    
                    robot_rig->robots[i].queue->push(OpenGripper);
                    robot_rig->robots[i].queue->push(GoPickTop);
                    robot_rig->robots[i].queue->push(DescendToPick); // this method also closes gripper                                   
                    sleep(0.5);                   
                    robot_rig->robots[i].queue->push(GoPickTop);
                    robot_rig->robots[i].queue->push(GoNeutral);

                }

                trial_data.state = ST_GET_BALLS;
            }

            // current trial info TODO
    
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
                    balls[0].rig_position.x = task_radius * exp_curr.trials[exp_curr.current_trial_idx-1].ball_xy.x + task_x_shift; 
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
                balls[0].rig_position.x = task_radius * exp_curr.trials[exp_curr.current_trial_idx].ball_xy.x + task_x_shift; 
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