    //    {
    //         ImGui::Begin("Grimlock Control");

    //         ImGui::InputInt("Ball counter", &grimlock_state.ball_idx);
    //         // ImGui::InputInt("Ramp state", &grimlock_state.ramp_state);


    //         if (ImGui::Button(grimlock_state.activate ? "Deactivate": "Activate"))
    //         {
    //             grimlock_state.activate = !grimlock_state.activate;
    //             if (grimlock_state.activate) {
    //                 grimlock_thread = std::thread(&grimlock_robot_process, grimlock_ip, &grimlock_state, &grimlock_queue, &grimlock_tcp_pos, &grimlock_tcp_rz);
    //             }
    //             else {
    //                 grimlock_thread.join();
    //             }
    //         }

    //         // if (ImGui::Button("Grab Ramp Shelf"))
    //         // {
    //         //     grimlock_queue.push(GrabRampShelf);
    //         // }

    //         // if (ImGui::Button("Place Ramp Arena"))
    //         // {
    //         //     grimlock_queue.push(PlaceRampArena);
    //         // }

    //         // if (ImGui::Button("Place Ramp At"))
    //         // {

    //         //     ramp_xyz = curriculum_ramp_loc.at(grimlock_state.ramp_state);
    //         //     ramp_angle = curriculum_ramp_rz.at(grimlock_state.ramp_state);

    //         //     // coordinate change to grabing point
    //         //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
    //         //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
    //         //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};

    //         //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
    //         //     // change coordinates
    //         //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
    //         //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
    //         //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
    //         //     grimlock_queue.push(PlaceRampAt);
    //         //     grimlock_state.ramp_state++;
    //         // }

    //         if (grimlock_state.robot_state == 0) {
    //             ImGui::Checkbox("Next", &checkbox);
    //             ImGui::SameLine();
    //         }

    //         if (ImGui::Button("Grab Ball"))
    //         {
    //             grimlock_queue.push(GrabBall);
    //             grimlock_state.robot_state=1;
    //         }

    //         if (grimlock_state.robot_state == 1) {
    //             ImGui::Checkbox("Next", &checkbox);
    //             ImGui::SameLine();
    //         }

    //         if (ImGui::Button("Give Ball"))
    //         {
    //             grimlock_queue.push(GiveBall);
    //             grimlock_state.robot_state=2;
    //         }

    //         if (grimlock_state.robot_state == 2) {
    //             ImGui::Checkbox("Next", &checkbox);
    //             ImGui::SameLine();
    //         }

    //         if (ImGui::Button("Drop ball"))
    //         {
    //             grimlock_queue.push(DropBall);
    //             grimlock_state.ball_idx++;
    //             grimlock_state.robot_state=0;

    //         }

    //         // if (ImGui::Button("Place Ball Ramp"))
    //         // {
    //         //     grimlock_queue.push(PlaceBallRamp);
    //         // }

    //         // if (ImGui::Button("Pick Up Ramp"))
    //         // {
    //         //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
    //         //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
    //         //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};
    //         //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
    //         //     // change coordinates
    //         //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
    //         //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
    //         //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
    //         //     grimlock_queue.push(PickUpRamp);
    //         // }

    //         // if (ImGui::Button("Pick Up Ramp At"))
    //         // {
    //         //     grimlock_queue.push(PickUpRampAt);
    //         // }


    //         // if (ImGui::Button("Put Ramp Shelf"))
    //         // {
    //         //     grimlock_queue.push(PutRampShelf);
    //         // }

    //         // if (ImGui::Button("Replace Ramp"))
    //         // {
    //         //     ramp_xyz = curriculum_ramp_loc.at(grimlock_state.ramp_state);
    //         //     ramp_angle = curriculum_ramp_rz.at(grimlock_state.ramp_state);

    //         //     // coordinate change to grabing point
    //         //     vec3 z_axis = {0.0f, 0.0f, 1.0f};
    //         //     mat3 ramp_rotation_matrix = mat3_affine_rotate(z_axis, ramp_angle);
    //         //     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f};

    //         //     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
    //         //     // change coordinates
    //         //     grimlock_tcp_pos = rotation_matrix_grimlock * ramp_grab_xyz + tvec_grimlock;
    //         //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
    //         //     grimlock_tcp_rz = -ramp_angle - M_PI_2;
    //         //     grimlock_queue.push(ReplaceObject);
    //         //     grimlock_state.ramp_state++;

    //         // }

    //         // if (ImGui::Button("Go Home"))
    //         // {
    //         //     grimlock_queue.push(GoHomeLeft);
    //         // }

            
    //         // if (ImGui::Button("Go Above Arena"))
    //         // {
    //         //     grimlock_queue.push(GoAboveArena);
    //         // }

    //         // if (ImGui::Button("Go Home Rright"))
    //         // {
    //         //     grimlock_queue.push(GoHome);
    //         // }


    //         // if (ImGui::Button("Place Ball Arena"))
    //         // {
    //         //     grimlock_queue.push(PlaceBallArena);
    //         // }
            
    //         // if (ImGui::Button("Pick Up Ball"))
    //         // {
    //         //     grimlock_tcp_pos = rotation_matrix_grimlock * ball_xyz + tvec_grimlock;
    //         //     grimlock_tcp_pos = grimlock_tcp_pos / 1000.0f;
    //         //     grimlock_queue.push(PickUpBall);
    //         // }




    //         ImGui::End();
    //     }
