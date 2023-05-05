// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#include "grimlock.h"
#include <thread>
#include <chrono>
#include "IconsForkAwesome.h"
#include "utility.h"
#include <string.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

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
    glfwSwapInterval(1); // Enable vsync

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

    char grimlock_ip[] = "192.168.20.32";
    ControlState control_state;
    std::vector<std::thread> robot_threads;
    TSQueue<int> robot_queue; 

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
        if (control_state.ball_idx == 16) {control_state.ball_idx = 0;}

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
            ImGui::Begin("Jogging Control");

            if (ImGui::Button(control_state.jogging ? ICON_FK_YOUTUBE_PLAY: ICON_FK_STOP))
            {
                control_state.jogging = !control_state.jogging;
                if (control_state.jogging) {
                    robot_queue.push(InitiateJogging);
                } else {
                    robot_queue.push(StopJogging);
                }
            }

            if (ImGui::Button(ICON_FK_ARROW_UP))
            {
                robot_queue.push(JogUp);
            }


            ImGui::End();
        }


        {
            ImGui::Begin("Prototype Move");
            
            if (ImGui::Button("Go Home"))
            {
                robot_queue.push(GoHome);
            }

            if (ImGui::Button("GoWorksurface"))
            {
                robot_queue.push(GoWorksurface);
            }


            if (ImGui::Button("OpenGripper"))
            {
                robot_queue.push(OpenGripper);

            }

            if (ImGui::Button("CloseGripper"))
            {
                robot_queue.push(CloseGripper);
            }

           if (ImGui::Button("StopJ"))
            {
                robot_queue.push(StopJ);
            }

            if (ImGui::Button("StopL"))
            {
                robot_queue.push(StopL);
            }
            ImGui::End();
        }

        {
            ImGui::Begin("Grimlock Experiment Control");

            if (ImGui::Button(control_state.activate ? "Deactivate Robot": "Activate Grimlock"))
            {
                control_state.activate = !control_state.activate;
                if (control_state.activate) {
                    robot_threads.push_back(std::thread(&robot_process, grimlock_ip, &control_state, &robot_queue));
                }
                else {
                    for (auto &t : robot_threads)
                        t.join();
                    
                    for (int i = 0; i < robot_threads.size(); i++)
                    {
                        robot_threads.pop_back();
                    }
                }
            }

            ImGui::InputInt("Ball id", &control_state.ball_idx);

            if (ImGui::Button(control_state.simple_task ? "Simple" : "Hard"))
            {
                control_state.simple_task = !control_state.simple_task;
            }

            if (ImGui::Button("Grab ball"))
            {
                robot_queue.push(GrabBall);
            }

            if (ImGui::Button("Place ball ramp"))
            {
                robot_queue.push(PlaceBallRamp);
            }

            if (ImGui::Button("Drop ball"))
            {
                robot_queue.push(DropBall);
            }

            if (ImGui::Button(control_state.stop ? "Start Robot" : "Stop Robot"))
            {
                control_state.stop = !control_state.stop;
                for (int row = 0; row < robot_queue.size(); row++) {
                    robot_queue.pop();
                }
            }

            if (ImGui::BeginTable("table1", 1))
            {

                ImGui::TableSetupColumn("Action Queue");
                ImGui::TableHeadersRow();

                for (int row = 0; row < robot_queue.size(); row++)
                {
                    ImGui::TableNextRow();
                    for (int column = 0; column < 1; column++)
                    {
                        ImGui::TableSetColumnIndex(column);
                        char buf[32];
                        sprintf(buf, "%s", ActionPrimitivesStr[robot_queue.front()]);
                        ImGui::TextUnformatted(buf);
                    }
                }
                ImGui::EndTable();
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

    control_state.activate = false;
    for (auto &t : robot_threads)
        t.join();
                    

    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    // grimlock_control.stopScript();

    return 0;
}