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
#include "robot_base.h"
#include "robot_thread.h"
#include "network.h"

// A nice way of printing out the system time
std::string CurrentTimeStr()
{
    time_t now = time(NULL);
    return std::string(ctime(&now));
}
#define CURRENT_TIME_STR CurrentTimeStr().c_str()

double joint_position[21]{0};  // last dimension for the gripper 


void my_controller(const mjModel* m, mjData* d)
{
    for (int i=0; i<m->nu; i++) {
        d->ctrl[i] = joint_position[i];
    }
}

// Main code
int main(int argc, const char** argv)
{
    // enet 
    if (enet_initialize() != 0)
    {
        printf("Network innitialize failed.");
    }

    ENetPeer *server_connection;
    EnetContext client;
    if (enet_initialize(&client, 0, 1))
    {
        printf("Network Initialized!\n");
        server_connection = connect_peer(&client, 127, 0, 0, 1, 3333);
    }

    
    // MuJoCo data structures
    mjModel* m = NULL;                  // MuJoCo model
    mjvCamera cam;                      // abstract camera
    mjvOption opt;                      // visualization options
    mjvScene scn;                       // abstract scene
    mjrContext con;                     // custom GPU context
    mjData *d;


    load_model(m);
    d = mj_makeData(m);
    mj_resetData(m, d);
    mj_forward(m, d);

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
    // initialize visualization data structures
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_makeScene(m, &scn, 2000);                // space for 2000 objects
    mjr_makeContext(m, &con, mjFONTSCALE_150);   // model-specific context
    mjrRect viewport = mjr_maxViewport(&con);
    sceneBuffer.Unbind();

    cam.distance = 5;
    cam.lookat[0] = 0;
    cam.lookat[0] = 0;
    cam.lookat[0] = 0;
    cam.elevation = -35;

    mjcb_control = my_controller;

    
    RobotRig* robot_rig = (RobotRig *)malloc(sizeof(robot_rig));
    initialize_robot_rig_2c349(robot_rig);
    load_robot_configs(robot_rig, "config/2c349_robots");

    bool checkbox;

    Ramp ramp_object;
    ramp_object.state = 0;
    ramp_object.mocap = false;

    RobotTCP robot_tcp[3];

    // load curriculum
    std::string curriculum_file = "config/exp_rig_mm_degree1.json";
    std::vector<vec3> curriculum_ramp_loc;
    std::vector<f32> curriculum_ramp_rz;
    load_exp_rig_mm_degree(curriculum_file, curriculum_ramp_loc, curriculum_ramp_rz);
 
    // here only set optimus
    set_robot_ramp_tcp(curriculum_ramp_loc[0], curriculum_ramp_rz[0], &robot_rig->robots[1], &robot_tcp[1]);
    set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[0], curriculum_ramp_rz[0], &robot_rig->robots[1], &robot_tcp[1]);

    f32 last_time = tick();
    f32 current_time = tick();


    ImGuiIO &io = ImGui::GetIO();
    (void)io;

    int wedge_grab_id = mj_name2id(m, mjOBJ_JOINT, "wedge_jnt");
    std::cout << wedge_grab_id << std::endl;

    while (!glfwWindowShouldClose(window->render_target))
    {

        //networking 
        current_time = tick();
        // Handle All Incoming Packets and Send any enqued packets, does this need to be on another thread?
        service_network(&client, current_time - last_time, [&](const ENetEvent &evnt)
                        {
            switch (evnt.type)
                {
                //New connection request or an existing peer accepted our connection request
                case ENET_EVENT_TYPE_CONNECT:
                    {
                        if (evnt.peer == server_connection)
                        {
                            printf("Network: Successfully connected to server! \n");
                        }	
                    }
                    break;


                //Server has sent us a new packet
                case ENET_EVENT_TYPE_RECEIVE:
                    {
                        printf ("\n A packet of length %u was received from %s on channel %u.\n",
                                evnt.packet -> dataLength,
                                evnt.peer -> data,
                                evnt.channelID);

                        uint8_t* buffer_pointer = evnt.packet->data;
                        auto enet_scene = FetchGame::GetScene(buffer_pointer);
                        auto enet_ramp = enet_scene->ramp();

                        ramp_object.pos.x  = enet_ramp->position()->x();
                        ramp_object.pos.y  = enet_ramp->position()->y();
                        ramp_object.pos.z  = enet_ramp->position()->z();
                        ramp_object.orien = enet_ramp->orientation();
                        f32 ramp_angle_degree = degrees(ramp_object.orien);
                        std::cout << "Ramp: " << ramp_object.pos.x << ", "  << ramp_object.pos.y << ", " << ramp_object.pos.z << "," << "at angle (degrees):" << ramp_angle_degree << std::endl;

                        enet_packet_destroy(evnt.packet);
                    }
                    break;

                //Server has disconnected
                case ENET_EVENT_TYPE_DISCONNECT:
                    {
                        printf("Network: Server has disconnected!");
                    }
                    break;
                } });



        mjtNum simstart = d->time;
        while( d->time - simstart < 1.0/60.0 )
        {
            mj_step(m, d);
        }

        sceneBuffer.Bind();
        mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
        mjr_render(viewport, &scn, &con);
        sceneBuffer.Unbind();


        create_new_frame();
        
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

        {
            ImGui::Begin("Curriculum");

            if (ImGui::SliderInt("Curriculum", &ramp_object.state, 0, curriculum_ramp_loc.size()-1)) {

                mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
                vec3 rig2mujoco_tv = {0, 0, 457.468};
                vec3 mujoco_ramp_loc = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, curriculum_ramp_loc[ramp_object.state]);

                mjtNum z_axis[3] = {0, 0, 1};

                // set mocap wedge
                // d->mocap_pos[0] = mujoco_ramp_loc.x / 1000;
                // d->mocap_pos[1] = mujoco_ramp_loc.y / 1000;
                // d->mocap_pos[2] = mujoco_ramp_loc.z / 1000;
                // mju_axisAngle2Quat(d->mocap_quat, z_axis, curriculum_ramp_rz[ramp_object.state] - 3.14159);

                mjtNum new_wedge_pos[3] = {mujoco_ramp_loc.x / 1000, mujoco_ramp_loc.y / 1000, mujoco_ramp_loc.z / 1000};
                mjtNum new_wedge_quat[4];
                mju_axisAngle2Quat(new_wedge_quat, z_axis, curriculum_ramp_rz[ramp_object.state] - 3.14159);
                
                // set physics wedge
                mjtNum pose_new_wedge[7] = {new_wedge_pos[0], new_wedge_pos[1], new_wedge_pos[2], new_wedge_quat[0], new_wedge_quat[1], new_wedge_quat[2], new_wedge_quat[3]};
                mju_copy(&d->qpos[wedge_grab_id], pose_new_wedge, 7);

                if (robot_rig->robots[1].robot_state.activate) {
                    set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[1], &robot_tcp[1]);
                    set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[1], &robot_tcp[1]);
                    robot_rig->robots[1].queue->push(UpdateRampTcp);
                }
            }

            if (ImGui::Button(ramp_object.mocap? "Stop mocap": "Start mocap")) {
                ramp_object.mocap = !ramp_object.mocap;
            }

            ImGui::End();
        }

        if (ramp_object.mocap) {
            mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
            vec3 rig2mujoco_tv = {0, 0, 457.468};
            vec3 mujoco_ramp_loc = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, ramp_object.pos);
            
            d->mocap_pos[0] = mujoco_ramp_loc.x / 1000;
            d->mocap_pos[1] = mujoco_ramp_loc.y / 1000;
            d->mocap_pos[2] = mujoco_ramp_loc.z / 1000;

            mjtNum z_axis[3] = {0, 0, 1};
            mju_axisAngle2Quat(d->mocap_quat, z_axis, ramp_object.orien - 3.14159);
        }

        {
            if (ImGui::Begin("Robot Control")){
                ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);
            }


            if (ImGui::Button("Stop All Robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].robot_state.activate) {
                        robot_rig->robots[i].robot_state.stop = true;
                        robot_rig->robots[i].queue->push(StopJ);
                    }                    
                }
            }

            ImGui::SameLine();

            if (ImGui::Button("Start All Robots")) {
                for (u32 i = 0; i < robot_rig->num_robots; i++) {
                    if (robot_rig->robots[i].robot_state.activate) {
                        robot_rig->robots[i].robot_state.stop = false;
                    }                    
                }
            }
            ImGui::End();
        }

        for (u32 i = 0; i < robot_rig->num_robots; i++) {
            ImGui::Begin(robot_rig->robots[i].name);
            ImGui::Checkbox("Offline", &robot_rig->robots[i].robot_state.offline_mode);
            if (ImGui::Button(robot_rig->robots[i].robot_state.activate ? "Deactivate": "Activate"))
            {
                robot_rig->robots[i].robot_state.activate = !robot_rig->robots[i].robot_state.activate;
                if (robot_rig->robots[i].robot_state.activate) {
                    robot_rig->robots[i].queue = new TSQueue<int>;
                    u32 joint_start_pos = i * 7;
                    u32 actuator_velocity_pos = 6 + i*7;
                    robot_rig->robots[i].thread = new std::thread(&robot_work, &robot_rig->robots[i], i, &joint_position[joint_start_pos], &d->actuator_velocity[actuator_velocity_pos], &robot_tcp[i]);
                } else {
                    robot_rig->robots[i].thread->join();
                }
            }

            if (ImGui::Button("Open gripper"))
            {
                robot_rig->robots[i].queue->push(OpenGripper);
            }

            if (ImGui::Button("Close gripper"))
            {
                robot_rig->robots[i].queue->push(CloseGripper);
            }

            if (ImGui::Button("Grab ball"))
            {
                robot_rig->robots[i].queue->push(GrabBall);
            }

            if (ImGui::Button("Grab ramp shelf"))
            {
                robot_rig->robots[i].queue->push(GrabRampShelf);
            }

            if (ImGui::Button("Place ramp at"))
            {
                set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                robot_rig->robots[i].queue->push(PlaceRampAt);
            }

            if (ImGui::Button("Replace ramp"))
            {
                if (ramp_object.state == curriculum_ramp_loc.size() - 1) {
                    ramp_object.state = 0;
                } else {
                    ramp_object.state++;
                }
                set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                robot_rig->robots[i].queue->push(ReplaceObject);
            }

            ImGui::End();
        }

        render_a_frame(window);
    }

    for (u32 i = 0; i < robot_rig->num_robots; i++) {
        if (robot_rig->robots[i].robot_state.activate) {
            robot_rig->robots[i].robot_state.activate = false;
            robot_rig->robots[i].thread->join();
        }
    }

    gx_cleanup(window);
    return 0;
}