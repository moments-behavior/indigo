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


struct ShelterContext {
    bool network_on = false;
    bool entry_open = true;
    ENetPeer *peer;
};

// Main code
int main(int argc, const char** argv)
{
    // enet 
    if (enet_initialize() != 0)
    {
        printf("Network innitialize failed.");
    }

    ENetPeer *orange_connection;


    EnetContext client;
    if (enet_initialize(&client, 0, 2))
    {
        printf("Network Initialized!\n");
    }

    // for simple shelter
    ShelterContext shelter_context;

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

    
    RobotRig* robot_rig = (RobotRig *)malloc(sizeof(robot_rig));
    initialize_robot_rig_2c349(robot_rig);
    load_robot_configs(robot_rig, "config/2c349_robots");

    Ramp ramp_object;
    ramp_object.state = 0;
    ramp_object.mocap = false;
    int wedge_robot_id = 0;


    RobotTCP robot_tcp[3];

    std::string curriculum_file = "config/exp_rig_mm_degree1.json";
    std::vector<vec3> curriculum_ramp_loc;
    std::vector<f32> curriculum_ramp_rz;
    load_exp_rig_mm_degree(curriculum_file, curriculum_ramp_loc, curriculum_ramp_rz);
 
    // TODO: maybe need three wedge
    set_robot_ramp_tcp(curriculum_ramp_loc[0], curriculum_ramp_rz[0], &robot_rig->robots[wedge_robot_id], &robot_tcp[wedge_robot_id]);
    set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[0], curriculum_ramp_rz[0], &robot_rig->robots[wedge_robot_id], &robot_tcp[wedge_robot_id]);

    f32 last_time = tick();
    f32 current_time = tick();


    ImGuiIO &io = ImGui::GetIO();
    (void)io;

    int wedge_grab_id = mj_name2id(mj_c.m, mjOBJ_JOINT, "wedge_jnt");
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
                        if (evnt.peer == orange_connection)
                        {
                            printf("Network: Successfully connected to Orange! \n");
                        }
                        if (evnt.peer == shelter_context.peer)
                        {
                            printf("Network: Successfully connected to SimpleShelter! \n");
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

        step_mujoco(&mj_c);
        sceneBuffer.Bind();
        mujoco_update_render_scene(&mj_c, viewport);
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

        {
            ImGui::Begin("Curriculum");

            if (ImGui::SliderInt("Curriculum", &ramp_object.state, 0, curriculum_ramp_loc.size()-1)) {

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
                mju_copy(&mj_c.d->qpos[wedge_grab_id], pose_new_wedge, 7);

                if (robot_rig->robots[wedge_robot_id].robot_state.activate) {
                    set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[wedge_robot_id], &robot_tcp[wedge_robot_id]);
                    set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[wedge_robot_id], &robot_tcp[wedge_robot_id]);
                    robot_rig->robots[wedge_robot_id].queue->push(UpdateRampTcp);
                }
            }

            if (ImGui::Button("On floor")) {
                
                mjtNum new_wedge_pos[3] = {569.98 / 1000.0f, 1508.0 / 1000.0f, 1102.9 / 1000.0f};
                mjtNum new_wedge_quat[4];
                
                mjtNum z_axis[3] = {0, 0, 1};
                mju_axisAngle2Quat(new_wedge_quat, z_axis, 0.0f);
                
                // set physics wedge
                mjtNum pose_new_wedge[7] = {new_wedge_pos[0], new_wedge_pos[1], new_wedge_pos[2], new_wedge_quat[0], new_wedge_quat[1], new_wedge_quat[2], new_wedge_quat[3]};
                mju_copy(&mj_c.d->qpos[wedge_grab_id], pose_new_wedge, 7);

                if (robot_rig->robots[wedge_robot_id].robot_state.activate) {
                    set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[wedge_robot_id], &robot_tcp[wedge_robot_id]);
                    robot_rig->robots[wedge_robot_id].queue->push(UpdateRampTcp);
                }
            }

            if (ImGui::Button("Connect to Orange")) {
                orange_connection = connect_peer(&client, 127, 0, 0, 1, 3333);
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
            
            mj_c.d->mocap_pos[0] = mujoco_ramp_loc.x / 1000;
            mj_c.d->mocap_pos[1] = mujoco_ramp_loc.y / 1000;
            mj_c.d->mocap_pos[2] = mujoco_ramp_loc.z / 1000;

            mjtNum z_axis[3] = {0, 0, 1};
            mju_axisAngle2Quat(mj_c.d->mocap_quat, z_axis, ramp_object.orien - 3.14159);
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
                    robot_rig->robots[i].robot_state.state = 1;
                    robot_rig->robots[i].queue = new TSQueue<int>;
                    u32 joint_start_pos = i * 7;
                    u32 actuator_velocity_pos = 6 + i*7;
                    robot_rig->robots[i].thread = new std::thread(&robot_work, &robot_rig->robots[i], i, &joint_position[joint_start_pos], &mj_c.d->actuator_velocity[actuator_velocity_pos], &robot_tcp[i]);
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


            if (i != wedge_robot_id)
            {
                {
                    if (robot_rig->robots[i].robot_state.state == 1) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Grab ball"))
                    {
                        robot_rig->robots[i].queue->push(GrabBall);
                        robot_rig->robots[i].robot_state.state++;
                    }
                    ImGui::PopStyleColor(1);
                }

                {
                    if (robot_rig->robots[i].robot_state.state == 2) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                        
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Give ball"))
                    {
                        robot_rig->robots[i].queue->push(GiveBall);
                        robot_rig->robots[i].robot_state.state++;
                    }
                    ImGui::PopStyleColor(1);
                }

                {
                    if (robot_rig->robots[i].robot_state.state == 3) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Drop ball"))
                    {
                        robot_rig->robots[i].queue->push(DropBall);
                        robot_rig->robots[i].robot_state.state = 1;
                    }
                    ImGui::PopStyleColor(1);
                }
            }
        
            if (i == wedge_robot_id) 
            {
                {
                    if (robot_rig->robots[i].robot_state.state == 1) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Grab ramp floor"))
                    {
                        robot_rig->robots[i].queue->push(GrabRampFloor);
                        robot_rig->robots[i].robot_state.state++;
                    }

                    ImGui::PopStyleColor(1);
                }

                {
                    if (robot_rig->robots[i].robot_state.state == 2) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Place ramp at"))
                    {
                        set_robot_ramp_tcp(curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                        set_ramp_ball_drop_tcp(-74.5, curriculum_ramp_loc[ramp_object.state], curriculum_ramp_rz[ramp_object.state], &robot_rig->robots[i], &robot_tcp[i]);
                        robot_rig->robots[i].queue->push(PlaceRampAt);
                        robot_rig->robots[i].robot_state.state++;
                    }

                    ImGui::PopStyleColor(1);

                }

                {
                    if (robot_rig->robots[i].robot_state.state == 3) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Grab ball"))
                    {
                        robot_rig->robots[i].queue->push(GrabBall);
                        robot_rig->robots[i].robot_state.state++;
                    }
                    ImGui::PopStyleColor(1);
                }


                {
                    if (robot_rig->robots[i].robot_state.state == 4) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Place ball ramp"))
                    {
                        robot_rig->robots[i].queue->push(PlaceBallRamp);
                        robot_rig->robots[i].robot_state.state++;
                    }
                    ImGui::PopStyleColor(1);
                }

                {
                    if (robot_rig->robots[i].robot_state.state == 5) {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0, 0, 1.0f));
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.2f, 0.3f, 0.4f, 1.0f});
                    }

                    if (ImGui::Button("Drop ball"))
                    {
                        robot_rig->robots[i].queue->push(DropBall);
                        robot_rig->robots[i].robot_state.state = 3;
                    }
                    ImGui::PopStyleColor(1);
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
                    robot_rig->robots[i].robot_state.state = 3;
                }

                if (ImGui::Button("Put ramp floor"))
                {
                    robot_rig->robots[i].queue->push(PutRampFloor);
                } 

            }   

            // if (ImGui::Button("Get pose")) 
            // {
            //     robot_rig->robots[i].queue->push(GetPose);
            // }

            ImGui::End();
        }

        {
            ImGui::Begin("Simpleshelter");
            if (ImGui::Button(shelter_context.network_on ? "Connected": "Connect"))
            {
                shelter_context.peer = connect_peer(&client, 192, 168, 20, 40, 7777);
                std::cout << shelter_context.peer << std::endl;
                if (shelter_context.peer) {
                    shelter_context.network_on = true;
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
                enet_peer_send(shelter_context.peer, 0, packet);

            }

            if (ImGui::Button(shelter_context.entry_open ? "Close Door" : "Open Door"))
            {
                if (shelter_context.entry_open)
                {
                    ENetPacket *packet = enet_packet_create("Close Door",
                                                            strlen("Close Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    /* Send the packet to the peer over channel id 0. */
                    /* One could also broadcast the packet by         */
                    /* enet_host_broadcast (host, 0, packet);         */
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
                else
                {
                    ENetPacket *packet = enet_packet_create("Open Door",
                                                            strlen("Open Door") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    /* Send the packet to the peer over channel id 0. */
                    /* One could also broadcast the packet by         */
                    /* enet_host_broadcast (host, 0, packet);         */
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
                shelter_context.entry_open = !shelter_context.entry_open;
            }

            if (ImGui::Button("Ball Door Toggle"))
            {
               
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                /* Send the packet to the peer over channel id 0. */
                /* One could also broadcast the packet by         */
                /* enet_host_broadcast (host, 0, packet);         */
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (ImGui::Button("Restart Motors")) {
                ENetPacket *packet = enet_packet_create("Restart Motors",
                                                        strlen("Restart Motors") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                /* Send the packet to the peer over channel id 0. */
                /* One could also broadcast the packet by         */
                /* enet_host_broadcast (host, 0, packet);         */
                enet_peer_send(shelter_context.peer, 0, packet);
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