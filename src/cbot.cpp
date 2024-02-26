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


const float button_width = 400.0f;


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
    JoystickState js;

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

    Curriculum curr;    
    std::string curriculum_file = "config/experiment_curriculum/exp_run2edge.json";
    load_curriculum(curriculum_file, &curr);
    
    Experiment expt;
    // expt.info = (char*) malloc(100 * sizeof(char));
    // expt.info = new char[100];
    expt.info = "run2edge";
    
    expt.trial = -1;
    expt.radius = 0.3;
    expt.x_shift = 0.0;
    expt.reward_multiplier = 1;
    expt.robot_id = curr.trial[expt.trial].robot_id;
    expt.prev_robot_id = curr.trial[expt.trial].robot_id;    


    int id_task_x_shift = 0; 
    std::vector<float> list_task_x_shift = {0, -0.05, -0.1, -0.15};

    // int id_reward_multipier = 0;
    // std::vector<int> list_reward_multipier(shelter_state.reward_multiplier_list, shelter_state.reward_multiplier_list + sizeof(shelter_state.reward_multiplier_list) / sizeof(int));
    
    std::string trial_info;
    std::string reward_info;

    // initialize_balls(balls, &mj_c);

    TrialData trial_data;
    bool show_debug_window = false;
    bool robot_offline = false;
    bool shelter_offline = false;
    bool robot_dashboard_active = false;
    bool robot_activate = false;
    bool enable_joystick_input = false;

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
            ImVec2 canvas_p0 = ImGui::GetCursorScreenPos(); // ImDrawList API uses screen coordinates!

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

            ImGui::Begin("state machine");
            ImGui::Text(get_state_name(trial_data.state));
            ImGui::Text(get_event_name(trial_data.event));
            
            
           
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

            // robots: on/off-line
            if (ImGui::Checkbox("robot offline", &robot_offline))
            {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    robot_rig->robots[i].control_state.offline_mode = robot_offline;
                }
            }
            // shelter: on/off-line
            if(ImGui::Checkbox("shelter offline", &shelter_offline))
            {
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
                            std::this_thread::sleep_for(std::chrono::milliseconds(3000));
                            if(robot_rig->dashboards[i].client->isConnected())
                            {
                                robot_rig->dashboards[i].is_connected = true;
                                std::cout << "connected to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;

                                // if connected and dash is in remote control mode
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
                            else
                            {
                                robot_rig->dashboards[i].is_connected = false;
                                std::cerr << "cannot connect to " << robot_rig->dashboards[i].name << "'s online dash" << std::endl;
                            }
                            
                            
                        }
                    }
                } 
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
                        robot_rig->robots[i].thread = new std::thread(&robot_work, &robot_rig->robots[i], i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos]);
                    }
                }

                // initiation sequence
                for (u32 i = 0; i < robot_rig->num_robots; i++) {                    
                    robot_rig->robots[i].queue->push(OpenGripper); 
                    robot_rig->robots[i].queue->push(GoNeutral);
                    robot_rig->robots[i].queue->push(CloseGripper);
                }


                // shelter
                if (!shelter_state.activate && !shelter_offline) 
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
                        shelter_queue.push(CloseDoor); 
                        shelter_state.door_open=true;  
                    }
                } 
                
                // joystick
                init_joystick(&js);
                js.show_button_events = false;
            }

            
            if (robot_activate)
            {
                if (ImGui::Button(trial_data.activate ? "End Session": "Start New Session")) {
                    if (!trial_data.activate) 
                    {
                        trial_data.state = ST_HW_READY;
                        trial_data.event = EVT_START_SESSION;
                        trial_data.thread = new std::thread(&robot_manager, &trial_data, &curr, &expt, robot_rig, &shelter_queue);
                        trial_data.activate = true;
                        trial_data.which_trial = -1;                        
                    }                 
                    else 
                    {
                        // end session
                        trial_data.state = ST_EXIT;
                        trial_data.event = EVT_END_SESSION;
                        std::cout << "waiting for robot manager to clean up" << std::endl;                         
                        trial_data.thread->join();                        
                        trial_data.activate = false;
                        trial_data.count_succ = 0;
                        trial_data.count_fail = 0;
                        trial_data.which_trial = -1;
                        trial_data.state = ST_IDLE;
                    }
                }

                if(ImGui::Button(shelter_state.door_open? "Toggle close":"Toggle open"))
                {
                    if(shelter_state.door_open) {
                        shelter_queue.push(CloseDoor);
                    }
                    else    {
                        shelter_queue.push(OpenDoor);
                    }                    
                }



                
            }

            ImGui::End();
        }
        // dock: adjustments
        {
            ImGui::Begin("Adjustments");

            ImGui::Text("x shift distance %1.2f (m)", expt.x_shift);
            char radbtn__x_task_shift_name[50]; 
            for (int i = 0; i < list_task_x_shift.size(); i++) {                
                sprintf(radbtn__x_task_shift_name, "%1.2f", list_task_x_shift[i]); // Convert float to string
                if(ImGui::RadioButton( radbtn__x_task_shift_name, &id_task_x_shift, i))
                {
                    expt.x_shift = list_task_x_shift[id_task_x_shift];                    
                }
                ImGui::SameLine(0.0f,60.0f);
            }           
            ImGui::NewLine();
            ImGui::NewLine();


            // radio button for reward multiplier
            // ImGui::Text("reward multiplier (4ul x %d) ", shelter_state.reward_multiplier_list[shelter_state.reward_mul_idx]);
            // char radbtn__reward_mult_name[50]; 
            // for (int i = 0; i < list_reward_multipier.size(); i++) {                
            //     sprintf(radbtn__reward_mult_name, "%d", list_reward_multipier[i]); // Convert float to string
            //     if(ImGui::RadioButton(radbtn__reward_mult_name, &id_reward_multipier, i))
            //     {
            //         shelter_state.reward_mul_idx = i;                    
            //     }
            //     ImGui::SameLine(0.0f,60.0f);
            // }           
            
            // ImGui::NewLine();
            ImGui::NewLine();

            ping_joystick(&js);
            if(js.is_connected)            {
                ImGui::Checkbox("enable joystick control", &enable_joystick_input);
            }
            else {
                ImGui::Text("no joystick; replug to enable js input");
            }
                                    
            ImGui::End();
        }



        // dock:experiment control
        {
            ImGui::Begin("Experiment");


            ImGui::Text(expt.info.c_str());
            reward_info ="rewards: " + std::to_string(shelter_state.num_rewards) + " given";                           
            ImGui::Text(reward_info.c_str());
            
            

            // poll joystick
            if(js.is_connected && enable_joystick_input)    {
                poll_joystick(&js);
            }
            else{ 
                ping_joystick(&js);
            }

            
            if(trial_data.state==ST_HW_READY)       {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.1, 0.5f));                                                   
                if(ImGui::Button("Get balls",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_A))
                {
                    trial_data.event = EVT_GRAB_BALLS;                
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;

                }
                ImGui::PopStyleColor(1);
            }

            if(trial_data.state==ST_TRIAL_READY)    {       
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.1, 0.5f));                                   
                if(ImGui::Button("Setup new scene",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_A))
                {
                    trial_data.event = EVT_SETUP_NEW_SCENE;        
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
                ImGui::SameLine(0.0f, 10.0f);

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.9f, 0.1, 0.1, 0.5f));
                if(ImGui::Button("Setup easy scene",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_B))
                {
                    trial_data.event = EVT_SETUP_EASY_SCENE;        
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
                
            }


            if(trial_data.state==ST_BALL_PLACED)    {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.1, 0.5f) );                                                   
                if(ImGui::Button("Open door",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_A))
                {
                    trial_data.event = EVT_OPEN_DOOR;                    
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
            }
            
            if(trial_data.state==ST_ANIMAL_OUT)     {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.1, 0.5f));                                                              
                if(ImGui::Button("Reward 1X", ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_A))
                {
                    expt.reward_multiplier = 1;
                    trial_data.event = EVT_GIVE_REWARD;                    
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.9, 0.5f));                                                              
                if(ImGui::Button("Reward 2X", ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_X))
                {
                    expt.reward_multiplier = 2;
                    trial_data.event = EVT_GIVE_REWARD;                    
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }                
                ImGui::PopStyleColor(1);

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.9f, 0.9, 0.1, 0.5f));                                                              
                if(ImGui::Button("Reward 5X", ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_Y))
                {
                    expt.reward_multiplier = 5;
                    trial_data.event = EVT_GIVE_REWARD;                    
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }                
                ImGui::PopStyleColor(1);


                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.9f, 0.1, 0.1, 0.5f));                
                if(ImGui::Button("Close door",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_B))
                {
                    trial_data.event = EVT_CLOSE_DOOR;
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }                  
                ImGui::PopStyleColor(1);
            }            

            if(trial_data.state==ST_ANIMAL_IN)      {

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.1, 0.5f));                                   
                if(ImGui::Button("Clear + Setup next scene",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_A))
                {
                    trial_data.event = EVT_CLEAR_FOR_NEXT_TRIAL;
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
                ImGui::SameLine(0.0f, 10.0f);

                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.9f, 0.1, 0.1, 0.5f)); 
                if(ImGui::Button("Clear + Setup easy scene",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_B))
                {
                    trial_data.event = EVT_CLEAR_FOR_EASY_TRIAL;
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
               
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.1f, 0.9, 0.9, 0.5f));                 
                if(ImGui::Button("Open door",ImVec2(button_width, 0.0f)) || (js.evt_queued && js.btn_id == JS_BTN_X))
                {
                    trial_data.event = EVT_OPEN_DOOR;
                    js.evt_queued = false;
                    js.btn_id = JS_BTN_NULL;
                }
                ImGui::PopStyleColor(1);
            }
            
                                         
            ImGui::End(); //experiment control
        
        }

        render_a_frame(window);
    }

    // cleanup threads
    for (u32 i = 0; i < robot_rig->num_robots; i++) {
        if (robot_rig->robots[i].control_state.activate) {
            robot_rig->robots[i].control_state.activate = false;
            robot_rig->robots[i].thread->join();
        }
    }

    if(shelter_state.activate)
    {
        shelter_state.activate = false;
        shelter_thread.join();
    }    

    if (trial_data.activate) {
        trial_data.activate = false;
        trial_data.thread->join();
    }

    gx_cleanup(window);
    return 0;
}

