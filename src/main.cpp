// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#include "robot_control.h"
#include "dan_bot.h"
#include "ima_bot.h"
// #include "dan_bot.h"
// #include "ima_bot.h"
// #include "optimus.h"
#include "shelter.h"
#include <thread>
#include <chrono>
#include "IconsForkAwesome.h"
#include "utility.h"
#include <string.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <stdio.h>
// #include <linux/joystick.h>

#include <iostream>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
#define ENET_IMPLEMENTATION
#include "enet.h"
#include "math.h"

#define DEG2RAD 3.14/180.0

// const char* device = "/dev/input/js0";
// int joystick_fd = open(device, O_RDONLY);
// js_event event;




// [Win32] Our example includes a copy of glfw3.lib pre-compiled with VS2010 to maximize ease of testing and compatibility with old VS compilers.
// To link with VS2010-era libraries, VS2015+ requires linking with legacy_stdio_definitions.lib, which we do using this pragma.
// Your own project should not be affected, as you are likely to link with a newer binary of GLFW that is adequate for your version of Visual Studio.
#if defined(_MSC_VER) && (_MSC_VER >= 1900) && !defined(IMGUI_DISABLE_WIN32_FUNCTIONS)
#pragma comment(lib, "legacy_stdio_definitions")
#endif

// This example can also compile and run with Emscripten! See 'Makefile.emscripten' for details.
#ifdef __EMSCRIPTEN__
#include "../libs/emscripten/emscripten_mainloop_stub.h"
#endif

static void glfw_error_callback(int error, const char *description)
{
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

// A nice way of printing out the system time
std::string CurrentTimeStr()
{
    time_t now = time(NULL);
    return std::string(ctime(&now));
}
#define CURRENT_TIME_STR CurrentTimeStr().c_str()


// Main code
int main(int, char **)
{
    glfwSetErrorCallback(glfw_error_callback);
    if (!glfwInit())
        return 1;

        // Decide GL+GLSL versions
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100
    const char *glsl_version = "#version 100";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
#elif defined(__APPLE__)
    // GL 3.2 + GLSL 150
    const char *glsl_version = "#version 150";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE); // 3.2+ only
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);           // Required on Mac
#else
    // GL 3.0 + GLSL 130
    const char *glsl_version = "#version 130";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    // glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);  // 3.2+ only
    // glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);            // 3.0+ only
#endif

    // Create window with graphics context
    GLFWwindow *window = glfwCreateWindow(1280, 720, "task : bsctrl", NULL, NULL);
    if (window == NULL)
        return 1;
    glfwMakeContextCurrent(window);
    glfwSwapInterval(0); // 1-->Enables vsync; 0-->Disables vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard; // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;  // Enable Gamepad Controls

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    // ImGui::StyleColorsLight();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glsl_version);

    // Load a nice font
    io.Fonts->AddFontFromFileTTF("fonts/Roboto-Regular.ttf", 25.0f);
    // merge in icons from Font Awesome
    static const ImWchar icons_ranges[] = {ICON_MIN_FK, ICON_MAX_16_FK, 0};
    ImFontConfig icons_config;
    icons_config.MergeMode = true;
    icons_config.PixelSnapH = true;
    io.Fonts->AddFontFromFileTTF("fonts/forkawesome-webfont.ttf", 25.0f, &icons_config, icons_ranges);

    // Our state
    ImVec4 clear_color = ImVec4(0.45f, 0.8f, 0.60f, 1.00f);

    char dan_bot_ip[] = "192.168.1.50";    
    ControlState dan_bot_state;    
    std::thread dan_bot_thread;
    TSQueue<int> dan_bot_queue; 
    float dan_bot_task_radius = 0.1;
    std::vector<uint16_t> num_trials;
    for(int i = 0; i < 6; i++) 
    {
        num_trials.push_back(0);
    }
    DashboardClient dan_bot_dash(dan_bot_ip,29999,true);    
    
      char ima_bot_ip[] = "192.168.1.20";
    ControlState ima_bot_state;
    std::thread ima_bot_thread;
    TSQueue<int> ima_bot_queue; 

    char shelter_port[] = "/dev/ttyACM0";
    int shelter_baud = 115200;
    ShelterState shelter_state;
    std::thread shelter_thread;
    TSQueue<int> shelter_queue;
    std::string toggle_btn_text = "Toggle door";

    

    int obstacle_state = 0; 
    int move_obstacle = 0;
    bool change_color = false;
    bool checkbox;
   
    
    vec3 dan_bot_tcp_pos;
    f32 dan_bot_tcp_rz;
    mat3 rotation_matrix_dan_bot = mat3_diagonal(1.0);
    vec3 tvec_dan_bot = {2.92761431, -1166.32374045, 279.28798844};

    vec3 ima_bot_tcp_pos;
    f32 ima_bot_tcp_rz;
    mat3 rotation_matrix_ima_bot = {-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0};
    vec3 tvec_ima_bot = {-1.40768614, -1176.17124577, 278.54366178};

    
    bool network_on = false;
    ENetHost *client;
    ENetPeer *peer;
    ENetEvent event;

    // Main loop
#ifdef __EMSCRIPTEN__
    // For an Emscripten build we are disabling file-system access, so let's not attempt to do a fopen() of the imgui.ini file.
    // You may manually call LoadIniSettingsFromMemory() to load settings from your own storage.
    io.IniFilename = NULL;
    EMSCRIPTEN_MAINLOOP_BEGIN
#else
    while (!glfwWindowShouldClose(window))
#endif
    {
        
        // Poll and handle events (inputs, window resize, etc.)
        // You can read the io.WantCaptureMouse, io.WantCaptureKeyboard flags to tell if dear imgui wants to use your inputs.
        // - When io.WantCaptureMouse is true, do not dispatch mouse input data to your main application, or clear/overwrite your copy of the mouse data.
        // - When io.WantCaptureKeyboard is true, do not dispatch keyboard input data to your main application, or clear/overwrite your copy of the keyboard data.
        // Generally you may always pass all inputs to dear imgui, and hide them from your application based on those two flags.
        glfwPollEvents();

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();        
        ImGui::NewFrame();       
        // setup
        {
            ImGui::Begin("setup");
            
            // activate shelter
            if (ImGui::Button(shelter_state.activate ? "Deactivate shelter": "Activate shelter"))
            {
                shelter_state.activate = !shelter_state.activate;
                if (shelter_state.activate) 
                {
                    shelter_thread = std::thread(&shelter_process, &shelter_state , &shelter_queue);
                }
                else 
                {
                    shelter_thread.join();
                }
            }            
            

            // connect to robot dashboard server
            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button(dan_bot_dash.isConnected() ? "Robots connected!": "Connect to robot"))
            {
                dan_bot_dash.connect();                
                std::cout << "dashboard client connected" << std::endl;
            }



            //activate right robot
            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button(dan_bot_state.activate ? "Deactivate right bot": "Activate right bot"))
            {
                dan_bot_state.activate = !dan_bot_state.activate; 
                std::cout << dan_bot_state.activate << std::endl;               
                if (dan_bot_state.activate) 
                {                    
                    dan_bot_state.end_thread = false;
                    dan_bot_thread = std::thread(&dan_robot_process, dan_bot_ip, &dan_bot_state, &dan_bot_queue);
                }
                else 
                {   
                    std::cout << "deactivating right bot" << std::endl;
                    dan_bot_thread.join();
                    dan_bot_state.end_thread = false;
                }
            }
            if(dan_bot_state.end_thread)
            {
                dan_bot_thread.join();
                dan_bot_state.end_thread = false;
            }
            


            

            ImGui::End();
        }        

        // experiment control
        {

            ImGui::Begin("experiment control");

            


            // robot fixed moves
            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            ImGui::TextColored(ImVec4(1,1,0,1), "FIXED : " );

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("home"))
            {
                if(!dan_bot_state.stop)
                {
                    dan_bot_queue.push(GoHome);
                }
                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("center"))
            {
                if(!dan_bot_state.stop)        
                {
                    dan_bot_queue.push(GoTableMid);
                }        
                    
                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("doorstep"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_queue.push(GoDoorStep);
                }
                    
            }


            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            
            ImGui::SliderFloat("rotation", &dan_bot_task_radius, 0.1, 0.4);
            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            ImGui::TextColored(ImVec4(1,0,0,1), "PERIMETER : " );
            

            //ImGui::SameLine(0.0f, 50.0f);

            if (ImGui::Button("-3"))
            {
                if(!dan_bot_state.stop)                
                {
                    // assign taret perimeter point 
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(0.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) - dan_bot_task_radius*cos(0.0*DEG2RAD);
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(0) += 1;
                }
                    
            }

            ImGui::SameLine(0.0f, 10.0f);

            if (ImGui::Button("-2"))
            {
                if(!dan_bot_state.stop)                
                {
                    // assign taret perimeter point 
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(30.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) - dan_bot_task_radius*cos(30.0*DEG2RAD);
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(1) += 1;
                }
                    
            }
            ImGui::SameLine(0.0f, 10.0f);
            if (ImGui::Button("-1"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(60.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) - dan_bot_task_radius*cos(60.0*DEG2RAD);
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(2) += 1;
                }
                    
            }
            ImGui::SameLine(0.0f, 10.0f);
            if (ImGui::Button("0"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(90.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) - dan_bot_task_radius*cos(90.0*DEG2RAD);
                    std::cout <<"here"<<std::endl;
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(3) += 1;
                }
                    
            }
            ImGui::SameLine(0.0f, 10.0f);
            if (ImGui::Button("1"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(60.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) + dan_bot_task_radius*cos(60.0*DEG2RAD);
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(4) += 1;
                }
                    
            }


            ImGui::SameLine(0.0f, 10.0f);
            if (ImGui::Button("1.5"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_state.tcp_perimeter.at(0) = dan_bot_state.tcp_center.at(0) - dan_bot_task_radius*sin(45.0*DEG2RAD);
                    dan_bot_state.tcp_perimeter.at(1) = dan_bot_state.tcp_center.at(1) + dan_bot_task_radius*cos(45.0*DEG2RAD);
                    dan_bot_queue.push(GoPerimeter);
                    num_trials.at(5) += 1;
                }
                    
            }

            for (const auto& value : num_trials) 
            {   
                       
                    ImGui::Text("%d, ", value);                 
                    ImGui::SameLine(0.0f, 10.0f); 
            }
            
            ImGui::Text("total trials");


            
            // reward button

            if (ImGui::Button("Give Reward"))
            {
                shelter_queue.push(GiveReward);                
            }
            ImGui::SameLine(0.0f,10.0f);
            ImGui::Text("%d rewards given ", shelter_state.num_rewards);
            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing


            // toggle button
            if (ImGui::Button(toggle_btn_text.c_str()))
            {
                shelter_queue.push(ToggleDoor);                
            }




            


            ImGui::End();

        }
        // shelter
        {
            ImGui::Begin("Shelter");

            if (ImGui::Button("  "))
            {
                //shelter_queue.push(GiveReward);                
            }

            if (ImGui::Button("Open Door"))
            {
                shelter_queue.push(OpenDoor);                
            }

            if (ImGui::Button("Close Door"))
            {
                shelter_queue.push(CloseDoor);                
            }

            if (ImGui::Button("Flush Ports"))
            {
                shelter_queue.push(FlushPorts);
            }
            
         
            ImGui::End();
        }

               
        // dan_bot
        {
            ImGui::Begin("Right Bot (Dan)");

            if (ImGui::Button("Open Gripper"))
            {
                dan_bot_queue.push(OpenGripper);                
            }

            if (ImGui::Button("Close Gripper"))
            {
                dan_bot_queue.push(CloseGripper);                
            }
          
            if (ImGui::Button("Get Joint Posn"))
            {
                dan_bot_queue.push(GetPoseJ);   
                
                std::cout<<"Joint position in Degreees"<<std::endl;
                for (const auto& value : dan_bot_state.joint_psn) 
                {                    
                    std::cout<<value*180.0/3.14 <<",";
                }
                std::cout<<""<<std::endl;

                std::cout<<"Joint position in Radians"<<std::endl;
                for (const auto& value : dan_bot_state.joint_psn) 
                {                    
                    std::cout<<value <<",";
                }
                std::cout<<""<<std::endl;
            }

            if (ImGui::Button("Get TCP Posn"))
            {
                dan_bot_queue.push(GetPoseP);   
                
                for (const auto& value : dan_bot_state.tcp_psn) 
                {                    
                    std::cout<<value <<",";
                }
                std::cout<<""<<std::endl;
            }

            if (ImGui::Button(dan_bot_state.teachmode ? "Freedrive -- Stop": "Freedrive -- Start"))
            {
                dan_bot_queue.push(ToggleTeachMode);                
            }

            if (ImGui::Button("Clear Safety Stop"))
            {                
                dan_bot_dash.closeSafetyPopup();
                std::cout << "clearing stops" << std::endl;
                dan_bot_dash.unlockProtectiveStop();                        
                std::cout << "unlocking protective stop" << std::endl;
                dan_bot_dash.powerOn();
                std::cout << "powering on" << std::endl;
                dan_bot_dash.brakeRelease();
                std::cout << "releasing brakes" << std::endl;
            }
                
 
            ImGui::End();
        }


       
        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    #ifdef __EMSCRIPTEN__
        EMSCRIPTEN_MAINLOOP_END;
    #endif

    if (dan_bot_state.activate) {
        dan_bot_state.activate = false;
        dan_bot_thread.join();
    }

    if (ima_bot_state.activate) {
        ima_bot_state.activate = false;
        ima_bot_thread.join();
    }

    if (shelter_state.activate) {
        shelter_state.activate = false;
        shelter_thread.join();
    }

    
    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    // dan_bot_control.stopScript();

    return 0;
}