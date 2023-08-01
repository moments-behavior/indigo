// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs
#include "robot_control.h"
#include "grimlock.h"
#include "bumblebee.h"
#include "optimus.h"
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
#define ENET_IMPLEMENTATION
#include "enet.h"
#include "fetch_generated.h"
#include "math.h"
#include "curriculum.h"
#include "periphery.h"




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
    ControlState grimlock_state;
    std::thread grimlock_thread;
    TSQueue<int> grimlock_queue; 

    char bumblebee_ip[] = "192.168.20.30";
    ControlState bumblebee_state;
    std::thread bumblebee_thread;
    TSQueue<int> bumblebee_queue; 


    char optimus_ip[] = "192.168.20.31";
    ControlState optimus_state;
    std::thread optimus_thread;
    TSQueue<int> optimus_queue; 

    int obstacle_state = 0; 
    int move_obstacle = 0;
    bool change_color = false;

    bool checkbox;
    vec3 ball_xyz = {0.0, 0.0, 0.0};
    vec3 ramp_xyz = {0.0, 0.0, 0.0};
    f32 ramp_angle = 0.0f;
    
    vec3 grimlock_tcp_pos;
    f32 grimlock_tcp_rz;
    mat3 rotation_matrix_grimlock = mat3_diagonal(1.0);
    vec3 tvec_grimlock = {2.92761431, -1166.32374045, 279.28798844};

    vec3 bumblebee_tcp_pos;
    f32 bumblebee_tcp_rz;
    mat3 rotation_matrix_bumblebee = {-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0};
    vec3 tvec_bumblebee = {-1.40768614, -1176.17124577, 278.54366178};

    vec3 optimus_tcp_pos;
    vec3 optimus_balldrop_tcp;
    f32 optimus_tcp_rz;
    mat3 rotation_matrix_optimus = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    vec3 tvec_optimus = {0.368184691, -1166.59016, 275.512858};


    // load curriculum
    std::string curriculum_file = "/home/user/src/fetch_analysis_examples/data/exp_rig_mm_radian.json";
    std::vector<vec3> curriculum_ramp_loc;
    std::vector<f32> curriculum_ramp_rz;
    load_exp_rig_mm_degree(curriculum_file, curriculum_ramp_loc, curriculum_ramp_rz);

    for (int i = 0; i < curriculum_ramp_loc.size(); i++) {
        printf("ramp at (mm): ");
        print_vec(curriculum_ramp_loc[i]);
        printf(", orientation: (radian): %f \n", curriculum_ramp_rz[i]);
    }

    bool network_on = false;
    ENetHost *client;
    ENetPeer *peer;
    ENetEvent event;

    bool button_network = false;
    unsigned int button_press = -1;
    int status, valread, client_fd;
    struct sockaddr_in serv_addr;
    unsigned int button_buffer[1] = { 0 };
    std::thread button_thread;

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
                            // need to parse the data
                            uint8_t* buffer_pointer = event.packet->data;
                            auto scene = FetchGame::GetScene(buffer_pointer);
                            auto ball = scene->ball();
                            ball_xyz.x = ball->position()->x();
                            ball_xyz.y = ball->position()->y();
                            ball_xyz.z = ball->position()->z();
                            std::cout << "Ball: " << ball_xyz.x << ", "  << ball_xyz.y << ", " << ball_xyz.z << "." << std::endl;  
                            auto ramp = scene->ramp();
                            ramp_xyz.x = ramp->position()->x();
                            ramp_xyz.y = ramp->position()->y();
                            ramp_xyz.z = ramp->position()->z();
                            ramp_angle = ramp->orientation();
                            f32 ramp_angle_degree = degrees(ramp_angle);
                            std::cout << "Ramp: " << ramp_xyz.x << ", "  << ramp_xyz.y << ", " << ramp_xyz.z << "," << "at angle (degrees):" << ramp_angle_degree << std::endl;  

                            /* Clean up the packet now that we're done using it. */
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
            ImGui::Begin("Application");
            if (ImGui::Button(network_on ? "Turn off network": "Start network"))
            {
                // initialization
                if (enet_initialize() != 0)
                {
                    printf("An error occurred while initializing ENet.\n");
                    return 1;
                }
                ENetAddress client_address;
                enet_address_set_ip(&client_address, "127.0.0.3");

                client = enet_host_create(&client_address, 1, 2, 0, 0, 1024);
                if (client == NULL)
                {
                    fprintf(stderr,
                            "An error occurred while trying to create an ENet client host.\n");
                    exit(EXIT_FAILURE);
                }

                ENetAddress host_address;
                enet_address_set_ip(&host_address, "127.0.0.1");
                host_address.port = 6005;

                /* Initiate the connection, allocating the two channels 0 and 1. */
                peer = enet_host_connect(client, &host_address, 2, 0);
                if (peer == NULL)
                {
                    fprintf(stderr,
                            "No available peers for initiating an ENet connection.\n");
                    exit(EXIT_FAILURE);
                }
                /* Wait up to 5 seconds for the connection attempt to succeed. */
                if (enet_host_service(client, &event, 5000) > 0 &&
                    event.type == ENET_EVENT_TYPE_CONNECT)
                {
                    puts("Connection succeeded.");
                    network_on = true;
                }
                else
                {
                    /* Either the 5 seconds are up or a disconnect event was */
                    /* received. Reset the peer in the event the 5 seconds   */
                    /* had run out without any significant event.            */
                    enet_peer_reset(peer);
                    puts("Connection failed.");
                }
            }

            if (ImGui::Button(button_network ? "Connected": "Connect to button")) {
                if ((client_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0) {
                    printf("\n Socket creation error \n");
                    return -1;
                }
                serv_addr.sin_family = AF_INET;
                serv_addr.sin_port = htons(4243);
                if (inet_pton(AF_INET, "10.42.0.169", &serv_addr.sin_addr)
                    <= 0) {
                    printf(
                        "\nInvalid address/ Address not supported \n");
                    return -1;
                }
            
                if ((status
                    = connect(client_fd, (struct sockaddr*)&serv_addr,
                            sizeof(serv_addr)))
                    < 0) {
                    printf("\nConnection failed. \n");
                    return -1;
                } else {
                    printf("\nConnected to server. \n");
                    button_network = true;
                }
                // start a thread for button
                button_thread = std::thread(&button_receiver, client_fd, button_buffer, &button_network, &button_press);
            }

            ImGui::End();
        }

        if (optimus_state.ramp_state == 3) {
            optimus_state.ramp_state = 0;
        }

        {
            ImGui::Begin("Optimus Control");

            ImGui::InputInt("Ball counter", &optimus_state.ball_idx);
            ImGui::InputInt("Ramp state", &optimus_state.ramp_state);

            if (ImGui::Button(optimus_state.activate ? "Deactivate": "Activate"))
            {
                optimus_state.activate = !optimus_state.activate;
                if (optimus_state.activate) {
                    optimus_thread = std::thread(&optimus_robot_process, optimus_ip, &optimus_state, &optimus_queue, &optimus_tcp_pos, &optimus_tcp_rz, &optimus_balldrop_tcp, &button_press);
                }
                else {
                    optimus_thread.join();
                }
            }

            if (ImGui::Button("Grab Ramp Shelf"))
            {
                optimus_queue.push(GrabRampShelf);
            }

            if (ImGui::Button("Place Ramp At"))
            {

                ramp_xyz = curriculum_ramp_loc.at(optimus_state.ramp_state);
                ramp_angle = curriculum_ramp_rz.at(optimus_state.ramp_state);

                // coordinate change to grabing point
                vec3 z_axis = {0.0f, 0.0f, 1.0f};
                mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
                vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
                vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
                
                vec3 marker_to_drop = {50.0f, 0.0f, 0.0f}; 
                vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;

                // change coordinates
                optimus_tcp_pos = (rotation_matrix_optimus * ramp_grab_xyz + tvec_optimus) / 1000.0f;
                optimus_balldrop_tcp = (rotation_matrix_optimus * ramp_drop_xyz + tvec_optimus) / 1000.0f;
                optimus_tcp_rz = -ramp_angle;
                optimus_queue.push(PlaceRampAt);
                optimus_state.ramp_state++;
            }

            if (ImGui::Button("Get New Ball"))
            {
                optimus_queue.push(GetNewBall);
            }

            // if (ImGui::Button("Button Ball Drop"))
            // {
            //     optimus_queue.push(ButtonBallDrop);
            //     optimus_state.ball_idx++;
            // }

            if (optimus_state.robot_state == 1 && button_press != -1) {
                optimus_queue.push(ButtonBallDrop);
            }

            if (ImGui::Button("Replace Ramp"))
            {
                ramp_xyz = curriculum_ramp_loc.at(optimus_state.ramp_state);
                ramp_angle = curriculum_ramp_rz.at(optimus_state.ramp_state);

                // coordinate change to grabing point
                vec3 z_axis = {0.0f, 0.0f, 1.0f};
                mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
                vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
                vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;

                vec3 marker_to_drop = {50.0f, 0.0f, 0.0f}; 
                vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;

                // change coordinates
                optimus_tcp_pos = rotation_matrix_optimus * ramp_grab_xyz + tvec_optimus;
                optimus_tcp_pos = optimus_tcp_pos / 1000.0f;
                optimus_tcp_rz = -ramp_angle;
                optimus_queue.push(ReplaceObject);
                optimus_state.ramp_state++;
            }

            if (ImGui::Button("Pick Up Ramp At"))
            {
                optimus_queue.push(PickUpRampAt);
            }
            if (ImGui::Button("Put Ramp Shelf"))
            {
                optimus_queue.push(PutRampShelf);
            }

            if (ImGui::BeginTable("table1", 1))
            {

                ImGui::TableSetupColumn("Action Queue");
                ImGui::TableHeadersRow();

                for (int row = 0; row < optimus_queue.size(); row++)
                {
                    ImGui::TableNextRow();
                    for (int column = 0; column < 1; column++)
                    {
                        ImGui::TableSetColumnIndex(column);
                        char buf[32];
                        sprintf(buf, "%s", ActionPrimitivesStr[optimus_queue.at(row)]);
                        ImGui::TextUnformatted(buf);
                    }
                }
                ImGui::EndTable();
            }

            // if (ImGui::Button("Pick Up Ramp"))
            // {
            //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
            //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
            //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
            //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
            //     // change coordinates
            //     optimus_tcp_pos = rotation_matrix_optimus * ramp_grab_xyz + tvec_optimus;
            //     optimus_tcp_pos = optimus_tcp_pos / 1000.0f;
            //     optimus_tcp_rz = -ramp_angle;
            //     optimus_queue.push(PickUpRamp);
            // }

            // if (ImGui::Button("Pick Up Ball"))
            // {
            //     optimus_tcp_pos = rotation_matrix_optimus * ball_xyz + tvec_optimus;
            //     print_vec(optimus_tcp_pos);
            //     optimus_tcp_pos = optimus_tcp_pos / 1000.0f;
            //     optimus_queue.push(PickUpBall);
            // }

            // if (ImGui::Button("Place Ball Arena"))
            // {
            //     optimus_queue.push(PlaceBallArena);
            // }

            // if (optimus_state.robot_state == 0) {
            //     ImGui::Checkbox("Next", &checkbox);
            //     ImGui::SameLine();
            // }



            // if (optimus_state.robot_state == 1) {
            //     ImGui::Checkbox("Next", &checkbox);
            //     ImGui::SameLine();
            // }

            // if (ImGui::Button("Give Ball"))
            // {
            //     optimus_queue.push(GiveBall);
            //     optimus_state.robot_state=2;
            // }

            // if (optimus_state.robot_state == 2) {
            //     ImGui::Checkbox("Next", &checkbox);
            //     ImGui::SameLine();
            // }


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

    if (optimus_state.activate) {
        optimus_state.activate = false;
        optimus_thread.join();
    }

    if (button_network) {
        button_network = false;
        button_thread.join();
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