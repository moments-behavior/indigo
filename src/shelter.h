// #include "robot_control.h"

// void grimlock_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue, vec3* robot_tcp_pos, float* robot_tcp_rz) {
    
//     RTDEControlInterface robot_control(ip);
//     RTDEReceiveInterface robot_receive(ip);
//     RobotiqGripper gripper(ip, 63352, true);
//     gripper.connect();
//     // Test emergency release functionality
//     if (!gripper.isActive())
//     {
//         gripper.emergencyRelease(RobotiqGripper::OPEN);
//     }
//     std::cout << "Fault status: 0x" << std::hex << gripper.faultStatus() << std::dec << std::endl;
//     std::cout << "activating gripper" << std::endl;
//     gripper.activate();
//     gripper.setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
//     gripper.setUnit(RobotiqGripper::SPEED, RobotiqGripper::UNIT_NORMALIZED);
//     gripper.setUnit(RobotiqGripper::FORCE, RobotiqGripper::UNIT_NORMALIZED);

//     gripper.setPositionRange_mm(140);
//     std::cout << "OpenPosition: " << gripper.getOpenPosition() << "  ClosedPosition: " << gripper.getClosedPosition() << std::endl;
//     // We preset force and and speed so we don't need to pass it to the following move functions
//     gripper.setForce(0.3);
//     gripper.setSpeed(0.5);
//     gripper.move(70);

//     // get rid off off joints position 
//     std::vector<double> above_arena_tcp = {0.14012438798689, -0.5821294100839814, 0.8057132633364492, 9.032759929326267e-05, -3.1415415898433214, -0.00019261688557431142};
//     std::vector<double> above_arena_j = {-1.0392091909991663, -1.4036839765361329, -1.4960312843322754, -1.8135763607420863, 1.5699734687805176, 0.5319104194641113};
//     std::vector<double> out_of_camera_j = {0.39556360244750977, -1.7887522182860316, -0.16179800033569336, -1.654752870599264, -0.1336286703692835, -0.3313959280597132};
//     std::vector<double> out_of_camera_j_left = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};
//     std::vector<double> out_of_camera_tcp = {0.4659405959492545, -0.11822489548604821, 1.4235970963343239, 0.983483347595748, -1.6618163551764011, 1.9846161648157994};
//     std::vector<double> out_of_camera_tcp_left = {-0.38526563540433073, -0.17874544439624024, 1.410993848749974, -1.1560803223072715, -1.0641689998178403, 0.4691507235384074};
//     std::vector<double> ramp_shelf = {0.5724182529579154, 0.25564019454460146, 1.007907787848643, 3.14159, 0.0, 0.0};
//     std::vector<double> clear_off_shelf_tcp = {0.6230085369259406, -0.06987777070668345, 1.0243170331168634, 3.035680637918934, -0.8049897476367348, 0.005334740899866166};
//     std::vector<double> clear_off_shelf_j = {0.1702866554260254, -1.6165830097594203, -0.871924877166748, -2.2221275768675746, 1.5681209564208984, -0.8813431898700159};
//     std::vector<double> current_ramp_tcp;
    
//     f32 robot_speed = 1.2;
//     f32 robot_acc = 1.0;

//     while (control_state->activate) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(10));

//         while (!queue->empty()) {
//             int action = queue->pop();   
//             if (action == GoHome) {
//                 robot_control.moveJ(out_of_camera_j, 0.8, 0.6, true);  
//             }
//             if (action == GoHomeLeft) {
//                 robot_control.moveJ(out_of_camera_j_left, 0.8, 0.6, true);  
//             }
//             if (action == GoAboveArena) {
//                 robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
//             }
//             if (action == ObstacleMoveRight) {
//                 // move to ball location 
//                 // move above the obstacle
//                 // std::vector<double> obstacle_state_0 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, -0.9395557807565789, 2.997425042446853, -0.0014588180069705916};
//                 std::vector<double> obstacle_state_0 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
//                 std::vector<double> obstacle_state_1 = {0.05211269270881355, -0.977352942678405, 0.3229216833397347, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
//                 move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
//             }
//             if (action == ObstacleMoveLeft) {
//                 // move to ball location 
//                 std::vector<double> obstacle_state_0 = {0.05211269270881355, -0.977352942678405, 0.3229216833397347, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
//                 std::vector<double> obstacle_state_1 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
//                 move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
//             }
//             if (action == GrabBall) {
                
//                 // move to ball location 
//                 std::vector<double> ball_tcp = {-0.09515541835134515, 0.28330447055535884, 1.0206619055003239, -2.5222536864981753, 0.18381825968080992, -0.16709431889891618};
//                 std::vector<double> ball_to_dispenser = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

//                 std::vector<double> dispenser_tcp;
//                 for (int i = 0; i < ball_tcp.size(); i++)
//                     dispenser_tcp.push_back(ball_tcp[i] + ball_to_dispenser[i]);

//                 std::vector<double> out_of_camera_j_left_path = make_path_entry(out_of_camera_j_left, robot_speed, robot_acc, 0);
//                 std::vector<double> dispenser_tcp_path = make_path_entry(dispenser_tcp, robot_speed, robot_acc, 0);

//                 std::vector<double> ball_tcp_path = make_path_entry(ball_tcp, 0.8, 0.6, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_left_path});
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, dispenser_tcp_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_tcp_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
   
//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
//                 above_arena_j_path.push_back(1.2);
//                 above_arena_j_path.push_back(1.2);
//                 above_arena_j_path.push_back(0);

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, dispenser_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == GrabRampShelf) {
//                 std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);
//                 std::vector<double> above_ramp_shelf = ramp_shelf;
//                 above_ramp_shelf[2] = above_ramp_shelf[2] + 0.1;
//                 std::vector<double> above_ramp_shelf_path = make_path_entry(above_ramp_shelf, robot_speed, robot_acc, 0);
//                 std::vector<double> ramp_shelf_path = make_path_entry(ramp_shelf, 0.8, 0.6, 0);
//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_shelf_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ramp_shelf_path});

//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 std::vector<double> above_ramp_shelf_low = ramp_shelf; 
//                 above_ramp_shelf_low[2] = above_ramp_shelf_low[2] + 0.02;
//                 std::vector<double> above_ramp_shelf_low_path = make_path_entry(above_ramp_shelf_low, 0.8, 0.6, 0);
//                 std::vector<double> clear_off_shelf_tcp_path = make_path_entry(clear_off_shelf_tcp, robot_speed, robot_acc, 0);
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_low_path});
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, clear_off_shelf_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PutRampShelf){
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);
//                 std::vector<double> clear_off_shelf_j_path = make_path_entry(clear_off_shelf_j, robot_speed, robot_acc, 0);
//                 std::vector<double> above_ramp_shelf_low = ramp_shelf; 
//                 above_ramp_shelf_low[2] = above_ramp_shelf_low[2] + 0.02;
//                 std::vector<double> above_ramp_shelf_low_path = make_path_entry(above_ramp_shelf_low, robot_speed, robot_acc, 0);

//                 std::vector<double> ramp_shelf_slight_up = ramp_shelf;
//                 ramp_shelf_slight_up[2] = ramp_shelf_slight_up[2] + 0.005;
//                 std::vector<double> ramp_shelf_path = make_path_entry(ramp_shelf_slight_up, 0.8, 0.6, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, clear_off_shelf_j_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_low_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ramp_shelf_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 std::vector<double> above_ramp_shelf = ramp_shelf; 
//                 above_ramp_shelf[2] = above_ramp_shelf[2] + 0.1;
//                 std::vector<double> above_ramp_shelf_path = make_path_entry(above_ramp_shelf, 0.8, 0.6, 0);
//                 std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PlaceRampAt) {
//                 std::vector<double> pick_tcp = above_arena_tcp;
//                 pick_tcp[0] = robot_tcp_pos->x;
//                 pick_tcp[1] = robot_tcp_pos->y;
//                 pick_tcp[2] = 0.50148;
//                 std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
//                 pick_tcp = robot_control.poseTrans(pick_tcp, relative_p);
//                 std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);
                
//                 // slowly move down 
//                 std::vector<double> pick_tcp_low = pick_tcp;
//                 pick_tcp_low[2] = 0.329047;
//                 current_ramp_tcp = pick_tcp_low;
//                 std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);
//                 // move up and then go home 
//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == ReplaceObject) {
//                 // grab ramp from old location 
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 std::vector<double> pick_tcp = current_ramp_tcp;
//                 pick_tcp[2] = 0.50148;
//                 std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);

//                 // go to above arena location, then go to above ramp
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);
                
//                 // slowly move down 
//                 std::vector<double> pick_tcp_low = pick_tcp;
//                 pick_tcp_low[2] = 0.329047;
//                 std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
                
//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 // put ramp in new location  
//                 std::vector<double> pick_tcp_path_zero_orien = pick_tcp;
//                 pick_tcp_path_zero_orien[2] = 0.429047;
//                 pick_tcp_path_zero_orien[3] = 0;
//                 pick_tcp_path_zero_orien[4] = -3.1415415898433214;
//                 pick_tcp_path_zero_orien[5] = 0;
//                 std::vector<double> pick_tcp_path_zero_orien_path = make_path_entry(pick_tcp_path_zero_orien, 0.8, 0.6, 0);

//                 // new location 
//                 std::vector<double> place_tcp = pick_tcp_path_zero_orien;
//                 place_tcp[0] = robot_tcp_pos->x;
//                 place_tcp[1] = robot_tcp_pos->y;
//                 std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
//                 place_tcp = robot_control.poseTrans(place_tcp, relative_p);
//                 std::vector<double> place_tcp_path = make_path_entry(place_tcp, 0.8, 0.6, 0);
                                
//                 // slowly move down 
//                 std::vector<double> place_tcp_low = place_tcp;
//                 place_tcp_low[2] = 0.329047;
//                 current_ramp_tcp = place_tcp_low;
//                 std::vector<double> place_tcp_low_path = make_path_entry(place_tcp_low, 0.8, 0.6, 0);

//                 ur_rtde::Path path1;
//                 path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path_zero_orien_path});
//                 path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_path});
//                 path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_low_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path1);
//                 }

//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 // get out of the way
//                 std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);
//                 // move up and then go home 
//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PlaceRampArena) {
//                 std::vector<double> drop_ball_t0 = {-0.6039449461091941, -0.500736383332437, 0.32752755896232155, 9.032759929326267e-05, -3.1415415898433214, -0.00019261688557431142};
//                 std::vector<double> relative_p = {0.0, 0.0, 0.0, 0, 0, -0.698132};
//                 std::vector<double> drop_ball_t = robot_control.poseTrans(drop_ball_t0, relative_p);
                
//                 std::vector<double> above_ramp_t = drop_ball_t;
//                 above_ramp_t[2] = drop_ball_t[2] + 0.1;

//                 ur_rtde::Path path;
//                 double velocity = 0.8;
//                 double acceleration = 0.6;

//                 std::vector<double> drop_ball_t_path;
//                 std::vector<double> above_ramp_t_path;

//                 for (int i = 0; i < above_ramp_t.size(); i++)
//                     above_ramp_t_path.push_back(above_ramp_t[i]);
//                 above_ramp_t_path.push_back(velocity);
//                 above_ramp_t_path.push_back(acceleration);
//                 above_ramp_t_path.push_back(0);

//                 for (int i = 0; i < drop_ball_t.size(); i++)
//                     drop_ball_t_path.push_back(drop_ball_t[i]);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0);
                
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
//                 above_arena_j_path.push_back(0.8);
//                 above_arena_j_path.push_back(0.6);
//                 above_arena_j_path.push_back(0);
                
//                 std::vector<double> out_of_camera_j_path(out_of_camera_j.begin(), out_of_camera_j.end());
//                 out_of_camera_j_path.push_back(1.2);
//                 out_of_camera_j_path.push_back(1.2);
//                 out_of_camera_j_path.push_back(0);

//                 // move up and then go home 
//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PlaceBallRamp) {

//                 std::vector<double> drop_ball_t = current_ramp_tcp;
//                 drop_ball_t[2] = 0.4103820686976264;
                
//                 std::vector<double> above_ramp_t = drop_ball_t;
//                 above_ramp_t[2] = drop_ball_t[2] + 0.15;

//                 ur_rtde::Path path;
//                 double velocity = 1.0;
//                 double acceleration = 1.0;

//                 std::vector<double> drop_ball_t_path = make_path_entry(drop_ball_t, 0.5, 0.5, 0);
//                 std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);
                
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
//             }

//             if (action == GiveBall) {
//                 std::vector<double> drop_ball_t; 
//                 drop_ball_t = {0.14012911977911227, -0.5821583612758228, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};

//                 std::vector<double> above_ramp_t = drop_ball_t;
//                 above_ramp_t[2] = drop_ball_t[2] + 0.1;

//                 ur_rtde::Path path;
//                 double velocity = 0.8;
//                 double acceleration = 0.6;

//                 std::vector<double> drop_ball_t_path;
//                 std::vector<double> above_ramp_t_path;

//                 for (int i = 0; i < above_ramp_t.size(); i++)
//                     above_ramp_t_path.push_back(above_ramp_t[i]);
//                 above_ramp_t_path.push_back(velocity);
//                 above_ramp_t_path.push_back(acceleration);
//                 above_ramp_t_path.push_back(0);

//                 for (int i = 0; i < drop_ball_t.size(); i++)
//                     drop_ball_t_path.push_back(drop_ball_t[i]);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0);
                
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
//             }

//             if (action == PickUpRampAt) {
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 std::vector<double> pick_tcp = current_ramp_tcp;
//                 pick_tcp[2] = 0.50148;
//                 std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);

//                 // go to above arena location, then go to above ramp
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);
                
//                 // slowly move down 
//                 std::vector<double> pick_tcp_low = pick_tcp;
//                 pick_tcp_low[2] = 0.329047;
//                 std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
                
//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                
//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PickUpRamp) {
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 140);
//                 }

//                 // go to above arena location, then go to above ramp
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);

//                 std::vector<double> pick_tcp = above_arena_tcp;
//                 pick_tcp[0] = robot_tcp_pos->x;
//                 pick_tcp[1] = robot_tcp_pos->y;
//                 pick_tcp[2] = 0.50148;
//                 std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
//                 pick_tcp = robot_control.poseTrans(pick_tcp, relative_p);
//                 std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);
                
//                 // slowly move down 
//                 std::vector<double> pick_tcp_low = pick_tcp;
//                 pick_tcp_low[2] = 0.329047;
//                 std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

//                 ur_rtde::Path path;
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
                
//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                
//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PickUpBall) {
//                 // it should take inputs from vision, right now just hard coded to test registration
//                 // gripper go to 70, move to above arena, use the tcp of the ball to pick up the ball 
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 70);
//                 }

//                 // need to check if it is a valid location before using object_tcp
//                 print_vec(*robot_tcp_pos);
//                 std::vector<double> object_tcp = {robot_tcp_pos->x, robot_tcp_pos->y, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
//                 std::cout << std::endl;


//                 std::vector<double> above_object = object_tcp;
//                 above_object[2] = above_object[2] + 0.10;

//                 ur_rtde::Path path;
//                 std::vector<double> object_tcp_path(object_tcp.begin(), object_tcp.end());
//                 object_tcp_path.push_back(0.8);
//                 object_tcp_path.push_back(0.8);
//                 object_tcp_path.push_back(0);
//                 std::vector<double> above_object_path(above_object.begin(), above_object.end());
//                 above_object_path.push_back(0.8);
//                 above_object_path.push_back(0.8);
//                 above_object_path.push_back(0);
//                 std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
//                 above_arena_j_path.push_back(0.8);
//                 above_arena_j_path.push_back(0.8);
//                 above_arena_j_path.push_back(0);

//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_object_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, object_tcp_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 // gripper close
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 ur_rtde::Path path2;
//                 path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_object_path});
//                 path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path2);
//                 }
//             }

//             if (action == PlaceBallArena){
//                 std::vector<double> drop_ball_t; 

//                 if (control_state->ball_idx % 3 == 0) {
//                     drop_ball_t = {0.14012911977911227, -0.5821583612758228, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
//                 } else if (control_state->ball_idx % 3 == 1) {
//                     drop_ball_t = {-0.20425455396001496, -0.8824986473232735, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
//                 } else if (control_state->ball_idx % 3 == 2) {
//                     drop_ball_t = {0.34661205265437794, -0.9786488193979884, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
//                 }

//                 std::vector<double> above_ramp_t = drop_ball_t;
//                 above_ramp_t[2] = drop_ball_t[2] + 0.1;

//                 ur_rtde::Path path;
//                 double velocity = 0.8;
//                 double acceleration = 0.6;

//                 std::vector<double> drop_ball_t_path;
//                 std::vector<double> above_ramp_t_path;

//                 for (int i = 0; i < above_ramp_t.size(); i++)
//                     above_ramp_t_path.push_back(above_ramp_t[i]);
//                 above_ramp_t_path.push_back(velocity);
//                 above_ramp_t_path.push_back(acceleration);
//                 above_ramp_t_path.push_back(0);

//                 for (int i = 0; i < drop_ball_t.size(); i++)
//                     drop_ball_t_path.push_back(drop_ball_t[i]);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0.5);
//                 drop_ball_t_path.push_back(0);
                
//                 path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }
//             }

//             if (action == DropBall) {               
//                 std::vector<double> above_ramp_t = robot_receive.getActualTCPPose();
//                 above_ramp_t[2] = above_ramp_t[2] + 0.1;

//                 std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, 0.5, 0.5, 0);
//                 std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);
//                state->activate) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(10));

//         while (!queue->empty()){
//             int action = queue->pop();
//             if (action == GoHome) {
//                 std::vector<double> home_j = {0.240322, -1.8224, 1.57128, -2.9112, -1.8073, -1.47553};
//                 gri                
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 70);
//                 }

//                 if (!control_state->stop) {
//                     move_path_async(&robot_control, control_state, path);
//                 }

//                 if (!control_state->stop) {
//                     moveJ_async(&robot_control, control_state, out_of_camera_j_left, robot_speed, robot_acc);
//                 }
//             }
//         }
//     }
    
//     robot_control.stopScript();
//     printf("Robot thread exit\n");
// }


// void robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue) {
    
//     RTDEControlInterface grimlock_control(ip);
//     RTDEReceiveInterface grimlock_receive(ip);
//     RobotiqGripper gripper(ip, 63352, true);
//     gripper.connect();
//     // Test emergency release functionality
//     if (!gripper.isActive())
//     {
//     gripper.emergencyRelease(RobotiqGripper::OPEN);
//     }
//     std::cout << "Fault status: 0x" << std::hex << gripper.faultStatus() << std::dec << std::endl;
//     std::cout << "activating gripper" << std::endl;
//     gripper.activate();
//     gripper.setUnit(RobotiqGripper::POSITION, RobotiqGripper::UNIT_MM);
//     gripper.setUnit(RobotiqGripper::SPEED, RobotiqGripper::UNIT_NORMALIZED);
//     gripper.setUnit(RobotiqGripper::FORCE, RobotiqGripper::UNIT_NORMALIZED);

//     gripper.setPositionRange_mm(140);
//     std::cout << "OpenPosition: " << gripper.getOpenPosition() << "  ClosedPosition: " << gripper.getClosedPosition()
//             << std::endl;
//     // We preset force and and speed so we don't need to pass it to the following move functions
//     gripper.setForce(0.05);
//     gripper.setSpeed(0.5);
//     gripper.move(70);

//     while (control_state->activate) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(10));

//         while (!queue->empty()){
//             int action = queue->pop();
//             if (action == GoHome) {
//                 std::vector<double> home_j = {0.240322, -1.8224, 1.57128, -2.9112, -1.8073, -1.47553};
//                 grimlock_control.moveJ(home_j, 0.8, 0.6, true);  
//             } else if (action == GoWorksurface) {
//                 std::vector<double> work_surface_j = {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195};
//                 grimlock_control.moveJ(work_surface_j, 1.0, 1.5, true);
//             } else if (action == OpenGripper) {
//                 gripper.move(70);
//             } else if (action == CloseGripper) {
//                 gripper.close();
//             } else if (action == InitiateJogging) {
//                 double speed_magnitude = 0.15;
//                 std::vector<double> speed_vector = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
//                 grimlock_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);
//             } else if (action == StopJogging) {
//                 grimlock_control.jogStop();
//             } else if (action == JogUp) {
//                 steady_clock::time_point t_start = grimlock_control.initPeriod();
//                 double speed_magnitude = 0.15;
//                 std::vector<double> speed_vector = {0.0, 0.0, -speed_magnitude, 0.0, 0.0, 0.0};
//                 grimlock_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);
//                 grimlock_control.waitPeriod(t_start);
//             } else if (action == StopJ) {
//                 grimlock_control.stopJ(1.0);
//             } else if (action == StopL) {
//                 grimlock_control.stopL(1.0);
//             } else if (action == GetPose) {
//                 std::vector<double> actual_tcp_pose = grimlock_receive.getActualTCPPose();
//                 std::vector<double> actual_joint_q = grimlock_receive.getActualQ();
//                 std::cout << "actual_tcp_pose: " << std::endl;
//                 for(int i=0; i < actual_tcp_pose.size(); i++)
//                     std::cout << actual_tcp_pose.at(i) << ' ';
//                 std::cout << std::endl;

//                 std::cout << "actual_joint_q: " << std::endl;
//                 for(int i=0; i < actual_joint_q.size(); i++)
//                     std::cout << actual_joint_q.at(i) << ' ';
//                 std::cout << std::endl;
                
//             } else if (action == GrabBall) {

//                 std::vector<double> home_j = {0.240322, -1.8224, 1.57128, -2.9112, -1.8073, -1.47553};
//                 std::vector<double> clear_shelf = {-1.0802, -1.96873, 1.16649, -0.916983, -1.15136, -0.928407};
//                 std::vector<double> close_to_ball_dispensor = {-2.5463, -2.12161, 1.16651, -0.916947, -1.15138, -0.928419};
//                 std::vector<double> grap_tcp = {0.00209015, 0.298193, 1.0572, -2.62833, -0.0229904, -7.00752e-05};
//                 std::vector<double> close_to_ball_tcp = {0.00449163, 0.270184, 1.10409, -2.62838, -0.0229149, 4.93617e-05};
                
//                 grimlock_control.moveJ(home_j, 2.0, 1.5, false);
                
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 70);}

//                 if (!control_state->stop) {
//                     moveJ_async(&grimlock_control, control_state, clear_shelf, 2.0, 1.5);}
//                 if (!control_state->stop) {
//                     moveJ_async(&grimlock_control, control_state, close_to_ball_dispensor, 1.5, 1.0);}
//                 if (!control_state->stop) {
//                     moveL_async(&grimlock_control, control_state, grap_tcp, 0.5, 0.5);}

//                 // grabbing 
//                 if (!control_state->stop) {
//                     gripper_close_async(&gripper, control_state);
//                 }

//                 // move back home 
//                 if (!control_state->stop) {
//                     moveL_async(&grimlock_control, control_state, close_to_ball_tcp, 0.5, 0.5);}
//                 if (!control_state->stop) {
//                     moveJ_async(&grimlock_control, control_state, clear_shelf, 1.5, 1.0);}
//                 if (!control_state->stop) {
//                     moveJ_async(&grimlock_control, control_state, home_j, 2.0, 1.5);}

//                 if (RobotiqGripper::STOPPED_INNER_OBJECT == gripper.objectDetectionStatus()) {
//                     control_state->ball_idx = control_state->ball_idx + 1;
//                 }

//             }  else if (action == DropBall) {
                
//                 std::vector<double> above_ramp_t = grimlock_receive.getActualTCPPose();
//                 above_ramp_t[2] = above_ramp_t[2] + 0.15;

//                 ur_rtde::Path path;
//                 double velocity = 1.3;
//                 double acceleration = 1.3;

//                 std::vector<double> above_ramp_t_path;

//                 for (int i = 0; i < above_ramp_t.size(); i++)
//                     above_ramp_t_path.push_back(above_ramp_t[i]);
//                 above_ramp_t_path.push_back(0.5);
//                 above_ramp_t_path.push_back(0.5);
//                 above_ramp_t_path.push_back(0);
                                
//                 path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
//                 path.addEntry({PathEntry::MoveJ,
//                                PathEntry::PositionJoints,
//                                {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}});
                               
//                 if (!control_state->stop) {
//                     gripper_open_sync(&gripper, control_state, 70);
//                 }

//                 if (!control_state->stop) {
//                     move_path_async(&grimlock_control, control_state, path);
//                 }

//             }
//         }
//     }
    
//     grimlock_control.stopScript();
//     printf("Robot thread exit\n");
// }

