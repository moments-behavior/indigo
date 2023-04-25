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
    control_state.exit = false;
    control_state.ball_idx = 0;
    control_state.simple_task = true;
    std::vector<std::thread> robot_threads;
    TSQueue<int> robot_queue; 
    ActionPrimitives selected_action;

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
            ImGui::Begin("Unitary Move");
            
            if (ImGui::Button("Go Home"))
            {
                selected_action = GoHome;
                robot_queue.push(selected_action);
            }

            if (ImGui::Button("GoWorksurface"))
            {
                selected_action = GoWorksurface;
                robot_queue.push(selected_action);
            }


            if (ImGui::Button("OpenGripper"))
            {
                selected_action = OpenGripper;
                robot_queue.push(selected_action);

            }

            if (ImGui::Button("CloseGripper"))
            {
                selected_action = CloseGripper;
                robot_queue.push(selected_action);
            }

           if (ImGui::Button("StopJ"))
            {
                selected_action = StopJ;
                robot_queue.push(selected_action);
            }

            if (ImGui::Button("StopL"))
            {
                selected_action = StopL;
                robot_queue.push(selected_action);
            }
            ImGui::End();
        }

        {
            ImGui::Begin("Grimlock Experiment Control");

            ImGui::InputInt("Ball id", &control_state.ball_idx);

            if (ImGui::Button(control_state.simple_task ? "Simple" : "Hard"))
            {
                control_state.simple_task = !control_state.simple_task;
            }

            if (ImGui::Button("Activate Grimlock"))
            {
                robot_threads.push_back(std::thread(&robot_process, grimlock_ip, &control_state, &robot_queue));
            }

            
            if (ImGui::Button("Grab ball"))
            {
                selected_action = GrabBall;
                robot_queue.push(selected_action);
            }


        //     if (ImGui::Button("Place ball ramp"))
        //     {
        //         std::vector<double> drop_ball_t; 
        //         // make the path, functionalize it 
        //         if (simple_task) {
        //             drop_ball_t = {-0.5148749125401396, -0.5874186224841548, 0.3507017711584146, -1.201906495998176, 2.729668816002247, -0.4719344430225414};
        //         } else {
        //             drop_ball_t = {-0.6039449461091941, -0.500736383332437, 0.3826673078527866, -1.2019741590191333, 2.729674424396362, -0.4719312874370168};
        //         }
                
        //         std::vector<double> above_ramp_t = drop_ball_t;
        //         above_ramp_t[2] = drop_ball_t[2] + 0.15;

        //         ur_rtde::Path path;
        //         double velocity = 1.3;
        //         double acceleration = 1.3;

        //         std::vector<double> drop_ball_t_path;
        //         std::vector<double> above_ramp_t_path;

        //         for (int i = 0; i < above_ramp_t.size(); i++)
        //             above_ramp_t_path.push_back(above_ramp_t[i]);
        //         above_ramp_t_path.push_back(velocity);
        //         above_ramp_t_path.push_back(acceleration);
        //         above_ramp_t_path.push_back(0);

        //         for (int i = 0; i < drop_ball_t.size(); i++)
        //             drop_ball_t_path.push_back(drop_ball_t[i]);
        //         drop_ball_t_path.push_back(0.5);
        //         drop_ball_t_path.push_back(0.5);
        //         drop_ball_t_path.push_back(0);
                
        //         path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
        //         path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

        //         // execute path, functionalize it 
        //         grimlock_control.movePath(path, true);

        //         // Wait for start of asynchronous operation
        //         while (grimlock_control.getAsyncOperationProgress() <= 0)
        //         {
        //             std::this_thread::sleep_for(std::chrono::milliseconds(10));
        //         }
        //         std::cout << "Async path started.. " << std::endl;
        //         // Wait for end of asynchronous operation
        //         int waypoint = -1;
        //         std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
        //         while (grimlock_control.getAsyncOperationProgress() >= 1)
        //         {
        //             std::this_thread::sleep_for(std::chrono::milliseconds(20));
        //             int new_waypoint = grimlock_control.getAsyncOperationProgress();
        //             if (new_waypoint != waypoint)
        //             {
        //                 waypoint = new_waypoint;
        //                 std::cout << "Moving to path waypoint " << waypoint << std::endl;
        //             }
        //         }
        //         std::cout << "Async path finished...\n\n"
        //                 << std::endl;
        //     }


        //     if (ImGui::Button("Drop ball"))
        //     {
        //         // open gripper 
        //         gripper.move(70);
        //         int status = gripper.waitForMotionComplete();
        //         printStatus(status);

        //         std::vector<double> above_ramp_t = grimlock_receive.getActualTCPPose();
        //         above_ramp_t[2] = above_ramp_t[2] + 0.15;

        //         ur_rtde::Path path;
        //         double velocity = 1.3;
        //         double acceleration = 1.3;

        //         std::vector<double> above_ramp_t_path;

        //         for (int i = 0; i < above_ramp_t.size(); i++)
        //             above_ramp_t_path.push_back(above_ramp_t[i]);
        //         above_ramp_t_path.push_back(0.5);
        //         above_ramp_t_path.push_back(0.5);
        //         above_ramp_t_path.push_back(0);
                                
        //         path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
        //         path.addEntry({PathEntry::MoveJ,
        //                        PathEntry::PositionJoints,
        //                        {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}});

        //         grimlock_control.movePath(path, true);

        //         // Wait for start of asynchronous operation
        //         while (grimlock_control.getAsyncOperationProgress() <= 0)
        //         {
        //             std::this_thread::sleep_for(std::chrono::milliseconds(10));
        //         }
        //         std::cout << "Async path started.. " << std::endl;
        //         // Wait for end of asynchronous operation
        //         int waypoint = -1;
        //         std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
        //         while (grimlock_control.getAsyncOperationProgress() >= 1)
        //         {
        //             std::this_thread::sleep_for(std::chrono::milliseconds(20));
        //             int new_waypoint = grimlock_control.getAsyncOperationProgress();
        //             if (new_waypoint != waypoint)
        //             {
        //                 waypoint = new_waypoint;
        //                 std::cout << "Moving to path waypoint " << waypoint << std::endl;
        //             }
        //         }
        //         std::cout << "Async path finished...\n\n"
        //                 << std::endl;
        //     }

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
                        sprintf(buf, "%d", robot_queue.front());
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

    control_state.exit = true;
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