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
// #include "implot.h"
#include <stdio.h>
#include <linux/joystick.h>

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


#define JS_EVENT_BUTTON         0x01    /* button pressed/released */
#define JS_EVENT_AXIS           0x02    /* joystick moved */
#define JS_EVENT_INIT           0x80    /* initial state of device */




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
    GLFWwindow *window = glfwCreateWindow(1280, 720, "cbot", NULL, NULL);
    if (window == NULL)
        return 1;
    glfwMakeContextCurrent(window);
    glfwSwapInterval(0); // 1-->Enables vsync; 0-->Disables vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    // ImPlot::CreateContext();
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
    
    std::vector<int> calib_delay_input;
    std::vector<float> calib_water_output;
    int temp_calib_delay_input = 10;
    int post_calib_delay_input = 125;
    float temp_calib_water_output = 1.25;
    float temp_desired_reward;

    char js_port[] = "/dev/input/js0";  
    bool is_js_connected = false;
    int joystick_fd = open(js_port, O_NONBLOCK);
    struct js_event js_evt;
    std::string js_event_string = "no event";
    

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
            

            // connect ima_bot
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
            

            

            if (ImGui::Button(is_js_connected? "joystick : PLUGGED (click to check)" : "joystick : UNPLUGGED (press to connect)"))
            {
                ImGui::SameLine(0.0f,10.0f);
                if(is_js_connected)
                {
                    joystick_fd = open(js_port, O_NONBLOCK);
                    if(joystick_fd >= 0)
                    {
                        is_js_connected = true;
                        js_event_string = "last event: connected" ;

                    }
                    else
                    {
                        is_js_connected = false;
                        js_event_string = "last event: disconnected" ;
                    }
                }
                else
                {
                    joystick_fd = open(js_port, O_NONBLOCK);
                    if(joystick_fd >= 0)
                    {
                        is_js_connected = true;
                        js_event_string = "last event: connected" ;

                    }

                }
                
                
            
            }
            ImGui::SameLine(0.0f,10.0f);
            ImGui::Text(js_event_string.c_str());
            ImGui::End();
        }        

        // experiment control
        {

            //poll joystick for different events
            while (read (joystick_fd, &js_evt, sizeof(js_evt)) > 0) {
                if(js_evt.type == JS_EVENT_BUTTON)
                {
                    switch (js_evt.number)
                    {
                    case 0:
                        if(js_evt.value == 1)
                        {
                            js_event_string = "last event: reward button" ;
                            shelter_queue.push(GiveReward);
                        } 
                        break;
                    
                    case 1:
                        if(js_evt.value == 1)
                        {
                            js_event_string = "last event: door button" ;
                            shelter_queue.push(ToggleDoor);
                        }
                        break;
                    
                    default:
                        break;
                    }
                }
            }


            ImGui::Begin("experiment control");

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



            // robot fixed moves
            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            ImGui::TextColored(ImVec4(1,1,0,1), "FIXED : " );

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Home"))
            {
                if(!dan_bot_state.stop)
                {
                    dan_bot_queue.push(GoHome);
                }
                

                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("TableMid"))
            {
                if(!dan_bot_state.stop)        
                {
                    dan_bot_queue.push(GoTableMid);
                }        
                    
                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("DoorStep"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_queue.push(GoDoorStep);
                }
                    
            }


            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            
            ImGui::TextColored(ImVec4(1,0,0,1), "RANDM : " );
            
            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Near"))
            {
                if(!dan_bot_state.stop)
                {
                    dan_bot_queue.push(GoRandNear);
                }
                    
                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Mid"))
            {
                if(!dan_bot_state.stop)
                {
                    dan_bot_queue.push(GoRandMid);
                }
                    
                
                
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Far"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_queue.push(GoRandFar);
                }
                    
                
                
            }





            ImGui::Dummy(ImVec2(0.0f, 20.0f)); // add some spacing
            
            ImGui::TextColored(ImVec4(1,0,0,1), "Delta : " );
            
            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Up"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_queue.push(GoUp);
                }
                    
            }

            ImGui::SameLine(0.0f, 50.0f);
            if (ImGui::Button("Down"))
            {
                if(!dan_bot_state.stop)                
                {
                    dan_bot_queue.push(GoDown);
                }
                    
            }

            


            ImGui::End();

        }
        // shelter
        {
            ImGui::Begin("Shelter");
        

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

        // calibration
        {
            ImGui::Begin("Port calibration");
            
            if(ImGui::Button(shelter_state.is_calib_mode ? "exit calib mode" : "enter calib mode"))
            {
                if(shelter_state.is_calib_mode)
                {
                    shelter_state.is_calib_mode = false;
                }
                else
                {
                    shelter_state.is_calib_mode = true;
                }
                calib_delay_input.clear();
                calib_water_output.clear(); 
                
            }
            
            if(shelter_state.is_calib_mode)
            {
                
                ImGui::InputInt("delay (ms)", &temp_calib_delay_input );
                ImGui::InputFloat("water (ml)", &temp_calib_water_output  );
                
                if(ImGui::Button("send calib command"))
                {
                    if(temp_calib_delay_input > 100)
                    {
                        shelter_queue.push(Calibrate);
                        shelter_state.calib_delay_input_ms = temp_calib_delay_input;
                        shelter_queue.push(TestDelayValue);
                    }
                }

                if(ImGui::Button("log data point"))
                {

                    calib_delay_input.push_back(temp_calib_delay_input);
                    calib_water_output.push_back(temp_calib_water_output);
                    std::cout<< "Added values to calibration data" << std::endl;
                }
            }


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
            ImGui::EndTable();

            if(calib_delay_input.size() > 1)
            {

                // Calculate means of x and y
                double meanX = 0.0;
                double meanY = 0.0;

                for (size_t i = 0; i < calib_delay_input.size(); ++i) {
                    meanX += calib_delay_input[i];
                    meanY += calib_water_output[i];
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

                
                ImGui::InputFloat("reward(uL)", &temp_desired_reward );
                ImGui::Text("use delay %f ms", (temp_desired_reward*0.001 - b)/m);
            }


            ImGui::InputInt("calibrated delay (ms)", &post_calib_delay_input);
            
            if(ImGui::Button("update calib value"))
            {
                shelter_state.updated_calib_value = post_calib_delay_input;
                shelter_queue.push(UpdateDelayValue);
            }
                       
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

    if(is_js_connected)
    {
        close(joystick_fd);
        is_js_connected = false;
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
    // ImPlot::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    // dan_bot_control.stopScript();


    return 0;
}