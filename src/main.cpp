// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#include "robot_control.h"
#include "grimlock.h"
#include "bumblebee.h"
#include "optimus.h"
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
// #include "fetch_generated.h" // -- used for serialized enet comm with Unity -- supressing currently
#include "math.h"
// #include "curriculum.h"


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

    char grimlock_ip[] = "192.168.10.50";
    ControlState grimlock_state;
    std::thread grimlock_thread;
    TSQueue<int> grimlock_queue; 

    char bumblebee_ip[] = "192.168.10.20";
    ControlState bumblebee_state;
    std::thread bumblebee_thread;
    TSQueue<int> bumblebee_queue; 

    char shelter_port[] = "/dev/ttyACM0";
    int shelter_baud = 115200;
    ShelterState shelter_state;
    std::thread shelter_thread;
    TSQueue<int> shelter_queue;

    

    int obstacle_state = 0; 
    int move_obstacle = 0;
    bool change_color = false;
    bool checkbox;
   
    
    vec3 grimlock_tcp_pos;
    f32 grimlock_tcp_rz;
    mat3 rotation_matrix_grimlock = mat3_diagonal(1.0);
    vec3 tvec_grimlock = {2.92761431, -1166.32374045, 279.28798844};

    vec3 bumblebee_tcp_pos;
    f32 bumblebee_tcp_rz;
    mat3 rotation_matrix_bumblebee = {-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0};
    vec3 tvec_bumblebee = {-1.40768614, -1176.17124577, 278.54366178};

    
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
        if (network_on) {
            while (enet_host_service(client, &event, 0) > 0) {
                switch (event.type) {
                    case ENET_EVENT_TYPE_CONNECT:
                        printf("\nA new client connected from %x:%u. %s\n", event.peer->address.ipv4, event.peer->address.port, CURRENT_TIME_STR);
                        /* Store any relevant client information here. */
                        break;
                    case ENET_EVENT_TYPE_RECEIVE:
                        {
                            printf("\nA packet of length %lu containing %s was received from %s on channel %u. %s.\n",
                                event.packet->dataLength,
                                event.packet->data,
                                event.peer->data,
                                event.channelID,
                                CURRENT_TIME_STR);

                   
                            enet_packet_destroy(event.packet);
                            break;
                        }
                    case ENET_EVENT_TYPE_DISCONNECT:
                        printf("\n%s disconnected. %s\n", event.peer->data, CURRENT_TIME_STR);
                        /* Reset the peer's client information. */
                        event.peer->data = NULL;
                        break;
                    case ENET_EVENT_TYPE_NONE:
                        break;                    
                }
            }
        }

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
        {
            ImGui::Begin("Shelter");

            if (ImGui::Button(shelter_state.activate ? "Deactivate": "Activate"))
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

            ImGui::Text("%d rewards given ", shelter_state.num_rewards);

            if (ImGui::Button("Give Reward"))
            {
                shelter_queue.push(GiveReward);                
            }

            if (ImGui::Button("Toggle Door"))
            {
                shelter_queue.push(ToggleDoor);                
            }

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
        {
            ImGui::Begin("Bumblebee Control");

            ImGui::InputInt("Ball counter", &bumblebee_state.ball_idx);

            if (ImGui::Button(bumblebee_state.activate ? "Deactivate": "Activate"))
            {
                bumblebee_state.activate = !bumblebee_state.activate;
                if (bumblebee_state.activate) {
                    bumblebee_thread = std::thread(&bumblebee_robot_process, bumblebee_ip, &bumblebee_state, &bumblebee_queue, &bumblebee_tcp_pos, &bumblebee_tcp_rz);
                }
                else {
                    bumblebee_thread.join();
                }
            }

            if (ImGui::Button("Open Gripper"))
            {
                bumblebee_queue.push(OpenGripper);                
            }

            if (ImGui::Button("Close Gripper"))
            {
                bumblebee_queue.push(CloseGripper);                
            }


            
            if (bumblebee_state.robot_state == 0) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Grab Ball"))
            {
                bumblebee_queue.push(GrabBall);
                bumblebee_state.robot_state=1;
            }


            if (bumblebee_state.robot_state == 1) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Give Ball"))
            {
                bumblebee_queue.push(GiveBall);
                bumblebee_state.robot_state=2;

            }

            if (bumblebee_state.robot_state == 2) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Drop ball"))
            {
                bumblebee_queue.push(DropBall);
                bumblebee_state.robot_state=0;
            }
           
            ImGui::End();
        }
       
      
        {
            ImGui::Begin("Grimlock Control");

            ImGui::InputInt("Ball counter", &grimlock_state.ball_idx);
            // ImGui::InputInt("Ramp state", &grimlock_state.ramp_state);


            if (ImGui::Button(grimlock_state.activate ? "Deactivate": "Activate"))
            {
                grimlock_state.activate = !grimlock_state.activate;
                if (grimlock_state.activate) {
                    grimlock_thread = std::thread(&grimlock_robot_process, grimlock_ip, &grimlock_state, &grimlock_queue, &grimlock_tcp_pos, &grimlock_tcp_rz);
                }
                else {
                    grimlock_thread.join();
                }
            }

          

            if (grimlock_state.robot_state == 0) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Grab Ball"))
            {
                grimlock_queue.push(GrabBall);
                grimlock_state.robot_state=1;
            }

            if (grimlock_state.robot_state == 1) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Give Ball"))
            {
                grimlock_queue.push(GiveBall);
                grimlock_state.robot_state=2;
            }

            if (grimlock_state.robot_state == 2) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Drop ball"))
            {
                grimlock_queue.push(DropBall);
                grimlock_state.ball_idx++;
                grimlock_state.robot_state=0;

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

    if (grimlock_state.activate) {
        grimlock_state.activate = false;
        grimlock_thread.join();
    }

    if (bumblebee_state.activate) {
        bumblebee_state.activate = false;
        bumblebee_thread.join();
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

    // grimlock_control.stopScript();

    return 0;
}