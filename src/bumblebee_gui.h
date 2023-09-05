// #ifndef BUMBLEBEE_GUI
// #define BUMBLEBEE_GUI
// #include "robot_control.h"
// #include "imgui.h"
// #include <thread>

// static void bumblebee_gui_control(ControlState* bumblebee_state, std::thread* bumblebee_thread)
// {
//     ImGui::Begin("Bumblebee Control");

//     ImGui::InputInt("Ball counter", &bumblebee_state->ball_idx);

//     if (ImGui::Button(bumblebee_state->activate ? "Deactivate": "Activate"))
//     {
//         bumblebee_state->activate = !bumblebee_state->activate;
//         if (bumblebee_state->activate) {
//             bumblebee_thread = std::thread(&bumblebee_robot_process, bumblebee_ip, &bumblebee_state, &bumblebee_queue, &bumblebee_tcp_pos, &bumblebee_tcp_rz);
//         }
//         else {
//             bumblebee_thread->join();
//         }
//     }


//     // if (ImGui::Button("Place Ball Arena"))
//     // {
//     //     bumblebee_queue.push(PlaceBallArena);
//     // }

//     if (bumblebee_state.robot_state == 0) {
//         ImGui::Checkbox("Next", &checkbox);
//         ImGui::SameLine();
//     }

//     if (ImGui::Button("Grab Ball"))
//     {
//         bumblebee_queue.push(GrabBall);
//         bumblebee_state.robot_state=1;
//     }

//     // if (ImGui::Button("Pick Up Ball"))
//     // {
//     //     bumblebee_tcp_pos = rotation_matrix_bumblebee * ball_xyz + tvec_bumblebee;
//     //     bumblebee_tcp_pos = bumblebee_tcp_pos / 1000.0f;
//     //     bumblebee_queue.push(PickUpBall);
//     // }

//     // if (ImGui::Button("Pick Up Ramp"))
//     // {
//     //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
//     //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
//     //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
//     //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
//     //     // change coordinates
//     //     bumblebee_tcp_pos = rotation_matrix_bumblebee * ramp_grab_xyz + tvec_bumblebee;
//     //     bumblebee_tcp_pos = bumblebee_tcp_pos / 1000.0f;
//     //     bumblebee_tcp_rz = M_PI_2 -ramp_angle;
//     //     bumblebee_queue.push(PickUpRamp);
//     // }

//     if (bumblebee_state.robot_state == 1) {
//         ImGui::Checkbox("Next", &checkbox);
//         ImGui::SameLine();
//     }

//     if (ImGui::Button("Give Ball"))
//     {
//         bumblebee_queue.push(GiveBall);
//         bumblebee_state.robot_state=2;

//     }

//     if (bumblebee_state.robot_state == 2) {
//         ImGui::Checkbox("Next", &checkbox);
//         ImGui::SameLine();
//     }

//     if (ImGui::Button("Drop ball"))
//     {
//         bumblebee_queue.push(DropBall);
//         bumblebee_state.robot_state=0;
//         bumblebee_state.ball_idx++;
//     }


//     // if (ImGui::Button("Go Home"))
//     // {
//     //     bumblebee_queue.push(GoHome);
//     // }

                
//     // if (ImGui::Button("Go Above Arena"))
//     // {
//     //     bumblebee_queue.push(GoAboveArena);
//     // }

//     ImGui::End();
            
// }
// #endif
