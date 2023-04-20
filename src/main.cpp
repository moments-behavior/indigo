// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
using namespace ur_rtde;
#include <chrono>
#include "IconsForkAwesome.h"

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

/**
 * Print object detection status of gripper
 */
void printStatus(int Status)
{
    switch (Status)
    {
    case RobotiqGripper::MOVING:
        std::cout << "moving";
        break;
    case RobotiqGripper::STOPPED_OUTER_OBJECT:
        std::cout << "outer object detected";
        break;
    case RobotiqGripper::STOPPED_INNER_OBJECT:
        std::cout << "inner object detected";
        break;
    case RobotiqGripper::AT_DEST:
        std::cout << "at destination";
        break;
    }

    std::cout << std::endl;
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


    // Load Fonts
    // - If no fonts are loaded, dear imgui will use the default font. You can also load multiple fonts and use ImGui::PushFont()/PopFont() to select them.
    // - AddFontFromFileTTF() will return the ImFont* so you can store it if you need to select the font among multiple.
    // - If the file cannot be loaded, the function will return NULL. Please handle those errors in your application (e.g. use an assertion, or display an error and quit).
    // - The fonts will be rasterized at a given size (w/ oversampling) and stored into a texture when calling ImFontAtlas::Build()/GetTexDataAsXXXX(), which ImGui_ImplXXXX_NewFrame below will call.
    // - Use '#define IMGUI_ENABLE_FREETYPE' in your imconfig file to use Freetype for higher quality font rendering.
    // - Read 'docs/FONTS.md' for more instructions and details.
    // - Remember that in C/C++ if you want to include a backslash \ in a string literal you need to write a double backslash \\ !
    // - Our Emscripten build process allows embedding fonts to be accessible at runtime from the "fonts/" folder. See Makefile.emscripten for details.
    // io.Fonts->AddFontDefault();
    // io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\segoeui.ttf", 18.0f);
    // io.Fonts->AddFontFromFileTTF("../../misc/fonts/DroidSans.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../misc/fonts/Roboto-Medium.ttf", 16.0f);
    // io.Fonts->AddFontFromFileTTF("../../misc/fonts/Cousine-Regular.ttf", 15.0f);
    // ImFont* font = io.Fonts->AddFontFromFileTTF("c:\\Windows\\Fonts\\ArialUni.ttf", 18.0f, NULL, io.Fonts->GetGlyphRangesJapanese());
    // IM_ASSERT(font != NULL);

    // Our state
    ImVec4 clear_color = ImVec4(0.45f, 0.8f, 0.60f, 1.00f);

    // initialize grimlock
    RTDEControlInterface grimlock_control("192.168.20.32");
    RTDEReceiveInterface grimlock_receive("192.168.20.32");
    RobotiqGripper gripper("192.168.20.32", 63352, true);
    gripper.connect();
    // Test emergency release functionality
    if (!gripper.isActive())
    {
    gripper.emergencyRelease(RobotiqGripper::OPEN);
    }
    std::cout << "Fault status: 0x" << std::hex << gripper.faultStatus() << std::dec << std::endl;
    std::cout << "activating gripper" << std::endl;
    gripper.activate();
    gripper.setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
    gripper.setUnit(RobotiqGripper::SPEED, RobotiqGripper::UNIT_NORMALIZED);
    gripper.setUnit(RobotiqGripper::FORCE, RobotiqGripper::UNIT_NORMALIZED);

    gripper.setPositionRange_mm(140);
    std::cout << "OpenPosition: " << gripper.getOpenPosition() << "  ClosedPosition: " << gripper.getClosedPosition()
            << std::endl;
    // We preset force and and speed so we don't need to pass it to the following move functions
    gripper.setForce(0.05);
    gripper.setSpeed(0.5);
    gripper.move(70);

    int ball_idx = 0;
    bool simple_task = true;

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
        if (ball_idx == 16) {ball_idx = 0;}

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
            ImGui::Begin("Grimlock Experiment Control");

            ImGui::InputInt("Ball id", &ball_idx);

            if (ImGui::Button(simple_task ? ICON_FK_BATTERY_EMPTY : ICON_FK_BATTERY_FULL))
            {
                simple_task = !simple_task;
            }



            if (ImGui::Button("Grab ball"))
            {
                ur_rtde::Path path;
                ur_rtde::Path path_reverse;

                double velocity = 1.3;
                double acceleration = 1.3;

                std::vector<double> first_ball_t = {-0.33578495717368995, 0.269444664482073, 0.9820136025051056, 3.141554034724478, -0.009170211620387286, 6.435904060177224e-05};
                
                int ball_row = ball_idx / 4;
                int ball_col =  ball_idx % 4; 

                std::vector<double> grab_ball_t = first_ball_t;
                grab_ball_t[0] += 0.066 * float(ball_row);
                grab_ball_t[1] += 0.066 * float(ball_col);
                
                std::vector<double> ball_z_up = grab_ball_t;
                ball_z_up[2] += 0.05;
                std::vector<double> ball_prepare_t;
                for (int i = 0; i < ball_z_up.size(); i++)
                    ball_prepare_t.push_back(ball_z_up[i]);
                ball_prepare_t.push_back(velocity);
                ball_prepare_t.push_back(acceleration);
                ball_prepare_t.push_back(0);

                std::vector<double> ball_t = ball_prepare_t;
                ball_t[2] -= 0.05;

                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}}); // move to initial position using movej with inverse kinematics
                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195, velocity, acceleration, 0}});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_prepare_t});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_t});


                std::cout << "Move path asynchronously with progress feedback..." << std::endl;
                grimlock_control.movePath(path, true);

                // Wait for start of asynchronous operation
                while (grimlock_control.getAsyncOperationProgress() <= 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                std::cout << "Async path started.. " << std::endl;
                // Wait for end of asynchronous operation
                int waypoint = -1;
                std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                while (grimlock_control.getAsyncOperationProgress() >= 1)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    int new_waypoint = grimlock_control.getAsyncOperationProgress();
                    if (new_waypoint != waypoint)
                    {
                        waypoint = new_waypoint;
                        std::cout << "Moving to path waypoint " << waypoint << std::endl;
                    }
                }
                std::cout << "Async path finished...\n\n"
                          << std::endl;

                // gripper close
                gripper.close();
                while (RobotiqGripper::MOVING == gripper.objectDetectionStatus())
                {
                    std::cout << "waiting..." << std::endl;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                printStatus(gripper.objectDetectionStatus());
            
                // if (RobotiqGripper::STOPPED_INNER_OBJECT == gripper.objectDetectionStatus()) 
                {
                    ball_idx = ball_idx + 1;
                    std::cout << "ball idx: " << ball_idx << std::endl;
                    // get ball, reverse the trajectories  
                    path_reverse.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_prepare_t});
                    path_reverse.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195, velocity, acceleration, 0}});
                    path_reverse.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}}); 
                    grimlock_control.movePath(path_reverse, true);

                    // Wait for start of asynchronous operation
                    while (grimlock_control.getAsyncOperationProgress() <= 0)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    }
                    std::cout << "Async path started.. " << std::endl;
                    // Wait for end of asynchronous operation
                    int waypoint = -1;
                    std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                    while (grimlock_control.getAsyncOperationProgress() >= 1)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        int new_waypoint = grimlock_control.getAsyncOperationProgress();
                        if (new_waypoint != waypoint)
                        {
                            waypoint = new_waypoint;
                            std::cout << "Moving to path waypoint " << waypoint << std::endl;
                        }
                    }
                    std::cout << "Async path finished...\n\n"
                            << std::endl;

                }
            }


            if (ImGui::Button("Place ball ramp"))
            {
                std::vector<double> drop_ball_t; 
                // make the path, functionalize it 
                if (simple_task) {
                    drop_ball_t = {-0.5148749125401396, -0.5874186224841548, 0.3507017711584146, -1.201906495998176, 2.729668816002247, -0.4719344430225414};
                } else {
                    drop_ball_t = {-0.5855226542850339, -0.5203333196176176, 0.3762851779921339, -1.2019521247324436, 2.7297374886525048, -0.471951611360602};
                }
                
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.3;
                double acceleration = 1.3;

                std::vector<double> drop_ball_t_path;
                std::vector<double> above_ramp_t_path;

                for (int i = 0; i < above_ramp_t.size(); i++)
                    above_ramp_t_path.push_back(above_ramp_t[i]);
                above_ramp_t_path.push_back(velocity);
                above_ramp_t_path.push_back(acceleration);
                above_ramp_t_path.push_back(0);

                for (int i = 0; i < drop_ball_t.size(); i++)
                    drop_ball_t_path.push_back(drop_ball_t[i]);
                drop_ball_t_path.push_back(0.5);
                drop_ball_t_path.push_back(0.5);
                drop_ball_t_path.push_back(0);
                
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

                // execute path, functionalize it 
                grimlock_control.movePath(path, true);

                // Wait for start of asynchronous operation
                while (grimlock_control.getAsyncOperationProgress() <= 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                std::cout << "Async path started.. " << std::endl;
                // Wait for end of asynchronous operation
                int waypoint = -1;
                std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                while (grimlock_control.getAsyncOperationProgress() >= 1)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    int new_waypoint = grimlock_control.getAsyncOperationProgress();
                    if (new_waypoint != waypoint)
                    {
                        waypoint = new_waypoint;
                        std::cout << "Moving to path waypoint " << waypoint << std::endl;
                    }
                }
                std::cout << "Async path finished...\n\n"
                        << std::endl;
            }


            if (ImGui::Button("Drop ball"))
            {
                // open gripper 
                gripper.move(70);
                int status = gripper.waitForMotionComplete();
                printStatus(status);

                std::vector<double> above_ramp_t = grimlock_receive.getActualTCPPose();
                above_ramp_t[2] = above_ramp_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.3;
                double acceleration = 1.3;

                std::vector<double> above_ramp_t_path;

                for (int i = 0; i < above_ramp_t.size(); i++)
                    above_ramp_t_path.push_back(above_ramp_t[i]);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0);
                                
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}});

                grimlock_control.movePath(path, true);

                // Wait for start of asynchronous operation
                while (grimlock_control.getAsyncOperationProgress() <= 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                std::cout << "Async path started.. " << std::endl;
                // Wait for end of asynchronous operation
                int waypoint = -1;
                std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                while (grimlock_control.getAsyncOperationProgress() >= 1)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    int new_waypoint = grimlock_control.getAsyncOperationProgress();
                    if (new_waypoint != waypoint)
                    {
                        waypoint = new_waypoint;
                        std::cout << "Moving to path waypoint " << waypoint << std::endl;
                    }
                }
                std::cout << "Async path finished...\n\n"
                        << std::endl;
            }


            ImGui::End();

        }

        {
            ImGui::Begin("Unitary Move");
            
            if (ImGui::Button("Go home"))
            {
                std::vector<double> home_j = {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766};
                grimlock_control.moveJ(home_j, 0.8, 0.6, true);
            }

            if (ImGui::Button("Gripper Open"))
            {
                gripper.move(70);
            }

            if (ImGui::Button("Gripper Close"))
            {
                gripper.close();
            }

            if (ImGui::Button("Move to worksurface"))
            {
                std::vector<double> work_surface_j = {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195};
                grimlock_control.moveJ(work_surface_j, 1.0, 1.5, true);
            }

           if (ImGui::Button("StopJ"))
            {
                grimlock_control.stopJ(1.0);
            }

            if (ImGui::Button("StopL"))
            {
                grimlock_control.stopL(1.0);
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

    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    grimlock_control.stopScript();

    return 0;
}