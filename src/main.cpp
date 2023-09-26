// Dear ImGui: standalone example application for GLFW + OpenGL 3, using programmable pipeline
// (GLFW is a cross-platform general purpose library for handling windows, inputs, OpenGL/Vulkan/Metal graphics context creation, etc.)
// If you are new to Dear ImGui, read documentation from the docs/ folder + read the top of imgui.cpp.
// Read online: https://github.com/ocornut/imgui/tree/master/docs

#include "FrameBuffer.h"
#include "mujoco.h"

#include "robot_control.h"
#include "grimlock.h"
#include "bumblebee.h"
#include "optimus.h"
#include <thread>
#include <chrono>
#include "IconsForkAwesome.h"
#include "utility.h"
#include <string.h>
#include "imgui_internal.h"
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


#include "simulated_robot.h"

// MuJoCo data structures
mjModel* m = NULL;                  // MuJoCo model
mjvCamera cam;                      // abstract camera
mjvOption opt;                      // visualization options
mjvScene scn;                       // abstract scene
mjrContext con;                     // custom GPU context
mjData *d;


// mouse interaction
bool button_left = false;
bool button_middle = false;
bool button_right =  false;
double lastx = 0;
double lasty = 0;
bool mujoco_viewport_forcused = false;

// mouse button callback
void mouse_button(GLFWwindow* window, int button, int act, int mods)
{
    // update button state
    button_left =   (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS);
    button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS);
    button_right =  (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS);

    // update mouse position
    glfwGetCursorPos(window, &lastx, &lasty);
}


// mouse move callback
void mouse_move(GLFWwindow* window, double xpos, double ypos)
{
    if (mujoco_viewport_forcused) {
        // no buttons down: nothing to do
        if( !button_left && !button_middle && !button_right )
            return;

        // compute mouse displacement, save
        double dx = xpos - lastx;
        double dy = ypos - lasty;
        lastx = xpos;
        lasty = ypos;

        // get current window size
        int width, height;
        glfwGetWindowSize(window, &width, &height);

        // get shift key state
        bool mod_shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS ||
                        glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS);

        // determine action based on mouse button
        mjtMouse action;
        if( button_right )
            action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
        else if( button_left )
            action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
        else
            action = mjMOUSE_ZOOM;

        // move camera
        mjv_moveCamera(m, action, dx/height, dy/height, &scn, &cam);
    }
}


// scroll callback
void scroll(GLFWwindow* window, double xoffset, double yoffset)
{
    if (mujoco_viewport_forcused) {
        // emulate vertical mouse motion = 5% of window height
        mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05*yoffset, &scn, &cam);
    }
}

int sign(int x) {
    return (x > 0) - (x < 0);
}


void load_model(int argc, const char ** argv, mjModel* &model)
{

	// load and compile model
	char error[1000] = "Could not load binary model";

	std::string full_path = "robots/universal_robots_ur10e/scene.xml";
	model = mj_loadXML(full_path.c_str(), 0, error, 1000);

	if (!model)
		mju_error_s("Load model error: %s", error);

}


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

double joint_position[6]{0}; 

void my_controller(const mjModel* m, mjData* d)
{
    for (int i=0; i<m->nu; i++) {
        d->ctrl[i] = joint_position[i];
    }
}


// Main code
int main(int argc, const char** argv)
{
  
  
  	load_model(argc, argv, m);
	d = mj_makeData(m);
	mj_resetData(m, d);
	mj_forward(m, d);

  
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
    if (!gladLoadGL((GLADloadfunc)glfwGetProcAddress)) {
		printf("Failed to initialize GLAD\n");
		exit(EXIT_FAILURE);
	}
    glfwSwapInterval(1); // Enable vsync


	FrameBuffer sceneBuffer(1280, 720);
	sceneBuffer.Bind();
	// initialize visualization data structures
	mjv_defaultCamera(&cam);
	mjv_defaultOption(&opt);
	mjv_defaultScene(&scn);
	mjr_defaultContext(&con);
	mjv_makeScene(m, &scn, 2000);                // space for 2000 objects
	mjr_makeContext(m, &con, mjFONTSCALE_150);   // model-specific context
	mjrRect viewport = mjr_maxViewport(&con);
	sceneBuffer.Unbind();


    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard; // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;  // Enable Gamepad Controls
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;         // Enable Docking

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    // ImGui::StyleColorsLight();

    // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular ones.
    ImGuiStyle& style = ImGui::GetStyle();
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
    {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }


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
    bool sync_virtual_robot = false;

    char simulated_ip[] = "172.17.0.2"; // simulating robot for optimus
    ControlState simulated_state;
    std::thread simulated_thread;
    TSQueue<int> simulated_queue; 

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

    vec3 simulated_tcp_pos;
    vec3 simulated_balldrop_tcp;
    f32 simulated_tcp_rz;
    mat3 rotation_matrix_simulated = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    vec3 tvec_simulated = {0.368184691, -1166.59016, 275.512858};

    // load curriculum
    std::string curriculum_file = "config/exp_rig_mm_radian.json";
    std::vector<vec3> curriculum_ramp_loc;
    std::vector<f32> curriculum_ramp_rz;
    load_exp_rig_mm_degree(curriculum_file, curriculum_ramp_loc, curriculum_ramp_rz);

    for (int i = 0; i < curriculum_ramp_loc.size(); i++) {
        printf("ramp at (mm): ");
        print_vec(curriculum_ramp_loc[i]);
        printf(", orientation: (radian): %f \n", curriculum_ramp_rz[i]);
    }

    // for simple shelter
    bool network_on = false;
    bool entry_open = true;
    bool ball_door_open = false;
    bool reward_open = false;
    ENetHost *client;
    ENetPeer *peer;
    ENetEvent event;

    bool button_network = false;
    unsigned int button_press = -1;
    int status, valread, client_fd;
    struct sockaddr_in serv_addr;
    unsigned int button_buffer[1] = { 0 };
    std::thread button_thread;    

    cam.distance = 5;
    mjcb_control = my_controller;


    while (!glfwWindowShouldClose(window))
    {

        mjtNum simstart = d->time;
        while( d->time - simstart < 1.0/60.0 )
        {
            mj_step(m, d);
        }

		// mj_step(m, d);


		sceneBuffer.Bind();
		mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
		mjr_render(viewport, &scn, &con);
		sceneBuffer.Unbind();

        if (network_on) {
            while (enet_host_service(client, &event, 0) > 0) {
                switch (event.type) {
                    case ENET_EVENT_TYPE_CONNECT:
                        printf("\nA new client connected from %x:%u. %s\n", event.peer->address.ipv4, event.peer->address.port, CURRENT_TIME_STR);
                        /* Store any relevant client information here. */
                        break;
                    case ENET_EVENT_TYPE_RECEIVE:
                        {
                            // printf("\nA packet of length %lu containing %s was received from %s on channel %u. %s.\n",
                            //     event.packet->dataLength,
                            //     event.packet->data,
                            //     event.peer->data,
                            //     event.channelID,
                            //     CURRENT_TIME_STR);
                            // // need to parse the data
                            // uint8_t* buffer_pointer = event.packet->data;
                            // auto scene = FetchGame::GetScene(buffer_pointer);
                            // auto ball = scene->ball();
                            // ball_xyz.x = ball->position()->x();
                            // ball_xyz.y = ball->position()->y();
                            // ball_xyz.z = ball->position()->z();
                            // std::cout << "Ball: " << ball_xyz.x << ", "  << ball_xyz.y << ", " << ball_xyz.z << "." << std::endl;  
                            // auto ramp = scene->ramp();
                            // ramp_xyz.x = ramp->position()->x();
                            // ramp_xyz.y = ramp->position()->y();
                            // ramp_xyz.z = ramp->position()->z();
                            // ramp_angle = ramp->orientation();
                            // f32 ramp_angle_degree = degrees(ramp_angle);
                            // std::cout << "Ramp: " << ramp_xyz.x << ", "  << ramp_xyz.y << ", " << ramp_xyz.z << "," << "at angle (degrees):" << ramp_angle_degree << std::endl;  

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
            if (ImGui::Begin("Robot Control")){
                ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);
            }

            if (ImGui::Button("Stop All Robots")) {
                if (optimus_state.activate) {
                    optimus_state.stop = true;
                    optimus_queue.push(StopJ);
                }
            }
        }
        ImGui::End();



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
                mjv_moveCamera(m, mjMOUSE_MOVE_H, 5 * sign(drag_delta_right.x)/height, 5 * sign(drag_delta_right.y)/height, &scn, &cam);

                ImVec2 drag_delta_left = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
                mjv_moveCamera(m, mjMOUSE_ROTATE_H, 5 * sign(drag_delta_left.x)/height, 5 * sign(drag_delta_left.y)/height, &scn, &cam);

                float wheel = ImGui::GetIO().MouseWheel;
                if (wheel) {
                    mjv_moveCamera(m, mjMOUSE_ZOOM, 0, wheel/10.0, &scn, &cam);
                }
            }

			ImGui::EndChild();
            ImGui::End();
		}


    
        // {
        //     ImGui::Begin("Initiation Gate"); 
        //     if (ImGui::Button(button_network ? "Connected": "Connect")) {
        //         if ((client_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0) {
        //             printf("\n Socket creation error \n");
        //             return -1;
        //         }
        //         serv_addr.sin_family = AF_INET;
        //         serv_addr.sin_port = htons(4242);
        //         if (inet_pton(AF_INET, "10.42.0.198", &serv_addr.sin_addr)
        //             <= 0) {
        //             printf(
        //                 "\nInvalid address/ Address not supported \n");
        //             return -1;
        //         }
            
        //         if ((status = connect(client_fd, (struct sockaddr*)&serv_addr, sizeof(serv_addr)))< 0) {
        //             printf("\nConnection failed. \n");
        //             return -1;
        //         } else {
        //             printf("\nConnected to server. \n");
        //             button_network = true;
        //         }
        //         // start a thread for button
        //         button_thread = std::thread(&button_receiver, client_fd, button_buffer, &button_network, &button_press);
        //     }
        //     if (ImGui::Button("Disconnect")) {
        //         button_network = false;
        //     }

        //     ImGui::End();
        // }
       
        {
            ImGui::Begin("Simpleshelter");
            if (ImGui::Button(network_on ? "Connected": "Connect"))
            {
                // initialization
                if (enet_initialize() != 0)
                {
                    printf("An error occurred while initializing ENet.\n");
                    return 1;
                }
                ENetAddress client_address;
                enet_address_set_ip(&client_address, "127.0.0.1");

                client = enet_host_create(NULL, 1, 2, 0, 0, 1024);
                if (client == NULL)
                {
                    fprintf(stderr,
                            "An error occurred while trying to create an ENet client host.\n");
                    exit(EXIT_FAILURE);
                }

                ENetAddress host_address;
                enet_address_set_ip(&host_address, "192.168.20.40");
                host_address.port = 7777;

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

            if (ImGui::Button("Reward"))
            {
                ENetPacket *packet = enet_packet_create("reward",
                                                        strlen("reward") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                /* Send the packet to the peer over channel id 0. */
                /* One could also broadcast the packet by         */
                /* enet_host_broadcast (host, 0, packet);         */
                enet_peer_send(peer, 0, packet);

                // Receive some events
                enet_host_service(client, &event, 0);
            }

            if (ImGui::Button(entry_open ? "Close Door" : "Open Door"))
            {
                if (entry_open)
                {
                    ENetPacket *packet = enet_packet_create("Close Door",
                                                            strlen("Close Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    /* Send the packet to the peer over channel id 0. */
                    /* One could also broadcast the packet by         */
                    /* enet_host_broadcast (host, 0, packet);         */
                    enet_peer_send(peer, 0, packet);
                    // Receive some events
                    enet_host_service(client, &event, 0);
                }
                else
                {
                    ENetPacket *packet = enet_packet_create("Open Door",
                                                            strlen("Open Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    /* Send the packet to the peer over channel id 0. */
                    /* One could also broadcast the packet by         */
                    /* enet_host_broadcast (host, 0, packet);         */
                    enet_peer_send(peer, 0, packet);
                    // Receive some events
                    enet_host_service(client, &event, 0);
                }
                entry_open = !entry_open;
            }

            if (ImGui::Button("Ball Door Toggle"))
            {
               
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                /* Send the packet to the peer over channel id 0. */
                /* One could also broadcast the packet by         */
                /* enet_host_broadcast (host, 0, packet);         */
                enet_peer_send(peer, 0, packet);

                // Receive some events
                enet_host_service(client, &event, 0);
            }

            if (ImGui::Button("Restart Motors")) {
                ENetPacket *packet = enet_packet_create("Restart Motors",
                                                        strlen("Restart Motors") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                /* Send the packet to the peer over channel id 0. */
                /* One could also broadcast the packet by         */
                /* enet_host_broadcast (host, 0, packet);         */
                enet_peer_send(peer, 0, packet);
            }

            ImGui::End();
        }

 
        if (optimus_state.ramp_state == curriculum_ramp_loc.size()) {
            optimus_state.ramp_state = 0;
        }

        // {
        //     ImGui::Begin("Gate Training");

        //     if (ImGui::Button("Get New Ball"))
        //     {
        //         optimus_queue.push(GetNewBall);
        //     }

        //     if (ImGui::Button("Start Button Training"))
        //     {   
        //         optimus_state.robot_state = 1;
        //     }

        //     if (ImGui::Button("End Button Training"))
        //     {   
        //         optimus_state.robot_state = 10;
        //     }

        //     if (optimus_state.robot_state == 1) {
        //         optimus_state.robot_state = 2;
        //         optimus_queue.push(GetNewBall);
        //     }

        //     if (optimus_state.robot_state == 3 && button_press == STATE_FIR_TRIGEERED) {
        //         optimus_queue.push(ButtonBallPrepare);
        //     }

        //     if (optimus_state.robot_state == 4 && button_press == STATE_RESET && optimus_state.last_action != ButtonBallRetract) {
        //         optimus_state.robot_state = 3;
        //         button_press = STATE_DEVICE_REST;
        //         optimus_queue.push(ButtonBallRetract);
        //     }

        //     if (optimus_state.robot_state == 4 && button_press == STATE_SEC_TRIGEERED) {
        //         optimus_state.robot_state = 5;
        //         button_press = STATE_DEVICE_REST;
        //         optimus_queue.push(ButtonBallDrop);
        //     }
        //     ImGui::End();

        // }


        // {
        //     ImGui::Begin("Simulated Robot Control");

        //     ImGui::InputInt("Ball counter", &simulated_state.ball_idx);
        //     ImGui::InputInt("Ramp state", &simulated_state.ramp_state);
        //     ImGui::InputInt("Robot state", &simulated_state.robot_state);

        //     if (ImGui::Button(simulated_state.activate ? "Deactivate": "Activate"))
        //     {
        //         simulated_state.activate = !optimus_state.activate;
        //         if (simulated_state.activate) {
        //             simulated_thread = std::thread(&simulated_robot_process, simulated_ip, &simulated_state, &simulated_queue, &simulated_tcp_pos, &simulated_tcp_rz, &simulated_balldrop_tcp, joint_position);
        //         }
        //         else {
        //             simulated_thread.join();
        //         }
        //     }
            

        //     if (ImGui::Button("Go Home"))
        //     {
        //         simulated_queue.push(GoHomeLeft);
        //     }

        //     if (ImGui::Button("Go Above Arena"))
        //     {
        //         simulated_queue.push(GoAboveArena);
        //     }

        //     if (ImGui::Button("Go Home Rright"))
        //     {
        //         simulated_queue.push(GoHome);
        //     }

        //     if (ImGui::Button("Sync Mujoco Robot"))
        //     {
        //         simulated_queue.push(SyncRTDE);
        //     }


        //     ImGui::End();

        // }



        {
            ImGui::Begin("Optimus Control");

            ImGui::InputInt("Ball counter", &optimus_state.ball_idx);
            ImGui::InputInt("Ramp state", &optimus_state.ramp_state);
            ImGui::InputInt("Robot state", &optimus_state.robot_state);

            if (ImGui::Button(optimus_state.activate ? "Deactivate": "Activate"))
            {
                optimus_state.activate = !optimus_state.activate;
                if (optimus_state.activate) {
                    optimus_thread = std::thread(&optimus_robot_process, optimus_ip, &optimus_state, &optimus_queue, &optimus_tcp_pos, &optimus_tcp_rz, &optimus_balldrop_tcp, &button_press, joint_position, &sync_virtual_robot);
                }
                else {
                    optimus_thread.join();
                }
            }

            if (ImGui::Button("Grab Ramp Shelf"))
            {
                optimus_queue.push(GrabRampShelf);
            }

            static float fx = -74.5f;
            if(ImGui::SliderFloat("Drop offset", &fx, 100.0f, -74.5f, "x = %.3f")) {

                f32 ramp_angle_in_radian = radians(26.57);
                f32 fz = -tan(ramp_angle_in_radian) * (fx);
                fz += 19.05 + 10; // 10 mm for a gap on the ramp
                vec3 marker_to_drop = {fx, 0.0f, fz}; 
                vec3 z_axis = {0.0f, 0.0f, 1.0f};
                mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
                vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
                optimus_balldrop_tcp = (rotation_matrix_optimus * ramp_drop_xyz + tvec_optimus) / 1000.0f;

                printf("ball drop xyz: " );
                print_vec(optimus_balldrop_tcp);
                printf("\n");
            };

            if (ImGui::Button("Place Ramp At"))
            {

                ramp_xyz = curriculum_ramp_loc.at(optimus_state.ramp_state);
                ramp_angle = curriculum_ramp_rz.at(optimus_state.ramp_state);

                // coordinate change to grabing point
                vec3 z_axis = {0.0f, 0.0f, 1.0f};
                mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
                vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
                vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;

                // change coordinates
                optimus_tcp_pos = (rotation_matrix_optimus * ramp_grab_xyz + tvec_optimus) / 1000.0f;

                f32 ramp_angle_in_radian = radians(26.57);
                f32 fz = -tan(ramp_angle_in_radian) * (fx);
                fz += 19.05 + 10; // 10 mm for a gap on the ramp
                vec3 marker_to_drop = {fx, 0.0f, fz}; 
                vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
                optimus_balldrop_tcp = (rotation_matrix_optimus * ramp_drop_xyz + tvec_optimus) / 1000.0f;

                optimus_tcp_rz = -ramp_angle;
                optimus_queue.push(PlaceRampAt);
                optimus_state.ramp_state++;

                printf("ball drop xyz: " );
                print_vec(optimus_balldrop_tcp);
                printf("\n");
            }


            if (optimus_state.robot_state == 10) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Grab ball"))
            {
                optimus_queue.push(GrabBall);
                optimus_state.robot_state = 11;
            }


            if (optimus_state.robot_state == 11) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Place Ball Ramp"))
            {
                optimus_queue.push(PlaceBallRamp);
                optimus_state.robot_state=12;
            }

            if (optimus_state.robot_state == 12) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }
            if (ImGui::Button("Drop ball"))
            {
                optimus_queue.push(DropBall);
                optimus_state.ball_idx++;
                optimus_state.robot_state=0;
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

                // change coordinates
                optimus_tcp_pos = (rotation_matrix_optimus * ramp_grab_xyz + tvec_optimus) / 1000.0f;

                f32 ramp_angle_in_radian = radians(26.57);
                f32 fz = -tan(ramp_angle_in_radian) * (fx);
                fz += 19.05 + 10; // 10 mm for a gap on the ramp
                vec3 marker_to_drop = {fx, 0.0f, fz}; 
                vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
                optimus_balldrop_tcp = (rotation_matrix_optimus * ramp_drop_xyz + tvec_optimus) / 1000.0f;

                optimus_tcp_rz = -ramp_angle;
                optimus_queue.push(ReplaceObject);
                optimus_state.ramp_state++;

                printf("ball drop xyz: " );
                print_vec(optimus_balldrop_tcp);
                printf("\n");
            }

            if (ImGui::Button("Pick Up Ramp At"))
            {
                optimus_queue.push(PickUpRampAt);
            }
            if (ImGui::Button("Put Ramp Shelf"))
            {
                optimus_queue.push(PutRampShelf);
            }

            if (ImGui::Button("Go Home"))
            {
                optimus_queue.push(GoHomeLeft);
            }

            // if (ImGui::Button("Go Above Arena"))
            // {
            //     optimus_queue.push(GoAboveArena);
            // }

            // if (ImGui::Button("Go Home Rright"))
            // {
            //     optimus_queue.push(GoHome);
            // }

            if (ImGui::Button("OpenGripper"))
            {
                optimus_queue.push(OpenGripper);

            }

            if (ImGui::Button("CloseGripper"))
            {
                optimus_queue.push(CloseGripper);
            }

            if (ImGui::Button("Sync Virtual Robot"))
            {
                sync_virtual_robot = true;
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

            // if (ImGui::Button("Grab Ramp Shelf"))
            // {
            //     grimlock_queue.push(GrabRampShelf);
            // }

            // if (ImGui::Button("Place Ramp Arena"))
            // {
            //     grimlock_queue.push(PlaceRampArena);
            // }

            // if (ImGui::Button("Place Ramp At"))
            // {

            //     ramp_xyz = curriculum_ramp_loc.at(grimlock_state.ramp_state);
            //     ramp_angle = curriculum_ramp_rz.at(grimlock_state.ramp_state);

            //     // coordinate change to grabing point
            //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
            //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
            //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};

            //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
            //     // change coordinates
            //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
            //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
            //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
            //     grimlock_queue.push(PlaceRampAt);
            //     grimlock_state.ramp_state++;
            // }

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

            // if (ImGui::Button("Place Ball Ramp"))
            // {
            //     grimlock_queue.push(PlaceBallRamp);
            // }

            // if (ImGui::Button("Pick Up Ramp"))
            // {
            //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
            //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
            //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
            //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
            //     // change coordinates
            //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
            //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
            //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
            //     grimlock_queue.push(PickUpRamp);
            // }

            // if (ImGui::Button("Pick Up Ramp At"))
            // {
            //     grimlock_queue.push(PickUpRampAt);
            // }


            // if (ImGui::Button("Put Ramp Shelf"))
            // {
            //     grimlock_queue.push(PutRampShelf);
            // }

            // if (ImGui::Button("Replace Ramp"))
            // {
            //     ramp_xyz = curriculum_ramp_loc.at(grimlock_state.ramp_state);
            //     ramp_angle = curriculum_ramp_rz.at(grimlock_state.ramp_state);

            //     // coordinate change to grabing point
            //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
            //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
            //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};

            //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
            //     // change coordinates
            //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
            //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
            //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
            //     grimlock_queue.push(ReplaceObject);
            //     grimlock_state.ramp_state++;

            // }

            // if (ImGui::Button("Go Home"))
            // {
            //     grimlock_queue.push(GoHomeLeft);
            // }

            
            // if (ImGui::Button("Go Above Arena"))
            // {
            //     grimlock_queue.push(GoAboveArena);
            // }

            // if (ImGui::Button("Go Home Rright"))
            // {
            //     grimlock_queue.push(GoHome);
            // }


            // if (ImGui::Button("Place Ball Arena"))
            // {
            //     grimlock_queue.push(PlaceBallArena);
            // }
            
            // if (ImGui::Button("Pick Up Ball"))
            // {
            //     grimlock_tcp_pos = rotation_matrix_grimlock * ball_xyz + tvec_grimlock;
            //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
            //     grimlock_queue.push(PickUpBall);
            // }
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


            // if (ImGui::Button("Place Ball Arena"))
            // {
            //     bumblebee_queue.push(PlaceBallArena);
            // }

            if (bumblebee_state.robot_state == 0) {
                ImGui::Checkbox("Next", &checkbox);
                ImGui::SameLine();
            }

            if (ImGui::Button("Grab Ball"))
            {
                bumblebee_queue.push(GrabBall);
                bumblebee_state.robot_state=1;
            }

            // if (ImGui::Button("Pick Up Ball"))
            // {
            //     bumblebee_tcp_pos = rotation_matrix_bumblebee * ball_xyz + tvec_bumblebee;
            //     bumblebee_tcp_pos = bumblebee_tcp_pos / 1000.0f;
            //     bumblebee_queue.push(PickUpBall);
            // }

            // if (ImGui::Button("Pick Up Ramp"))
            // {
            //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
            //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
            //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
            //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
            //     // change coordinates
            //     bumblebee_tcp_pos = rotation_matrix_bumblebee * ramp_grab_xyz + tvec_bumblebee;
            //     bumblebee_tcp_pos = bumblebee_tcp_pos / 1000.0f;
            //     bumblebee_tcp_rz = M_PI_2 -ramp_angle;
            //     bumblebee_queue.push(PickUpRamp);
            // }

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
                bumblebee_state.ball_idx++;
            }


            // if (ImGui::Button("Go Home"))
            // {
            //     bumblebee_queue.push(GoHome);
            // }

                        
            // if (ImGui::Button("Go Above Arena"))
            // {
            //     bumblebee_queue.push(GoAboveArena);
            // }

            ImGui::End();
                    
        }




       
        // {
        //     ImGui::Begin("Jogging Control");

        //     if (ImGui::Button(grimlock_state.jogging ? ICON_FK_YOUTUBE_PLAY: ICON_FK_STOP))
        //     {
        //         grimlock_state.jogging = !grimlock_state.jogging;
        //         if (grimlock_state.jogging) {
        //             grimlock_queue.push(InitiateJogging);
        //         } else {
        //             grimlock_queue.push(StopJogging);
        //         }
        //     }

        //     if (ImGui::Button(ICON_FK_ARROW_UP))
        //     {
        //         grimlock_queue.push(JogUp);
        //     }


        //     ImGui::End();
        // }


        // {
        //     ImGui::Begin("Prototype Move");

        //     if (ImGui::Button("Pose Trans")) {
        //         grimlock_queue.push(PoseTrans);
        //     }
            
        //     if (ImGui::Button("Go Home"))
        //     {
        //         grimlock_queue.push(GoHome);
        //     }

        //     if (ImGui::Button("GoWorksurface"))
        //     {
        //         grimlock_queue.push(GoWorksurface);
        //     }


        //     if (ImGui::Button("OpenGripper"))
        //     {
        //         grimlock_queue.push(OpenGripper);

        //     }

        //     if (ImGui::Button("CloseGripper"))
        //     {
        //         grimlock_queue.push(CloseGripper);
        //     }

        //    if (ImGui::Button("StopJ"))
        //     {
        //         grimlock_queue.push(StopJ);
        //     }

        //     if (ImGui::Button("StopL"))
        //     {
        //         grimlock_queue.push(StopL);
        //     }

        //     if (ImGui::Button("Get Pose"))
        //     {
        //         grimlock_queue.push(GetPose);
        //     }

        //     ImGui::End();
        // }

        // {
        //     ImGui::Begin("Grimlock Experiment Control");

        //     if (ImGui::Button(grimlock_state.activate ? "Deactivate Robot": "Activate Grimlock"))
        //     {
        //         grimlock_state.activate = !grimlock_state.activate;
        //         if (grimlock_state.activate) {
        //             grimlock_thread = std::thread(&robot_process, grimlock_ip, &grimlock_state, &grimlock_queue);
        //         }
        //         else {
        //             grimlock_thread.join();
        //         }
        //     }

        //     ImGui::InputInt("Ball id", &grimlock_state.ball_idx);

        //     if (ImGui::Button(grimlock_state.simple_task ? "Simple" : "Hard"))
        //     {
        //         grimlock_state.simple_task = !grimlock_state.simple_task;
        //     }

        //     if (ImGui::Button("Grab ball"))
        //     {
        //         grimlock_queue.push(GrabBall);
        //     }

        //     if (ImGui::Button("Place ball ramp"))
        //     {
        //         grimlock_queue.push(PlaceBallRamp);
        //     }

        //     if (ImGui::Button("Drop ball"))
        //     {
        //         grimlock_queue.push(DropBall);
        //     }

        //     if (ImGui::Button(grimlock_state.stop ? "Start Robot" : "Stop Robot"))
        //     {
        //         grimlock_state.stop = !grimlock_state.stop;
        //         for (int row = 0; row < grimlock_queue.size(); row++) {
        //             grimlock_queue.pop();
        //         }
        //     }

        //     if (ImGui::BeginTable("table1", 1))
        //     {

        //         ImGui::TableSetupColumn("Action Queue");
        //         ImGui::TableHeadersRow();

        //         for (int row = 0; row < grimlock_queue.size(); row++)
        //         {
        //             ImGui::TableNextRow();
        //             for (int column = 0; column < 1; column++)
        //             {
        //                 ImGui::TableSetColumnIndex(column);
        //                 char buf[32];
        //                 sprintf(buf, "%s", ActionPrimitivesStr[grimlock_queue.front()]);
        //                 ImGui::TextUnformatted(buf);
        //             }
        //         }
        //         ImGui::EndTable();
        //     }

        //     ImGui::End();
        // }
       
        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());




        // Update and Render additional Platform Windows
        // (Platform functions may change the current OpenGL context, so we save/restore it to make it easier to paste this code elsewhere.
        //  For this specific demo app we could also call glfwMakeContextCurrent(window) directly)
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
        {
            GLFWwindow* backup_current_context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(backup_current_context);
        }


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

    if (simulated_state.activate) {
        simulated_state.activate = false;
        simulated_thread.join();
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


    return 0;
}