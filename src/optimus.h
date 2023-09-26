#include "robot_control.h"


void sync_virtual_robot_thread(RTDEReceiveInterface* robot_receive, ControlState* control_state, double* joint_position, bool* sync_virtual_robot)
{
    while(control_state->activate) {
        if (*sync_virtual_robot) {
            std::vector<double> current_pos = robot_receive->getActualQ();
            for (int i=0; i < current_pos.size(); i++) {
                joint_position[i] = current_pos[i];
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void optimus_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue, vec3* robot_tcp_pos, float* robot_tcp_rz, vec3* robot_ball_tcp, unsigned int* button_press, double* joint_position, bool* sync_virtual_robot)
{
    RTDEControlInterface robot_control(ip);
    RTDEReceiveInterface robot_receive(ip);
    RobotiqGripper gripper(ip, 63352, true);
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
    gripper.setSpeed(0.9);
    gripper.move(70);

    std::vector<double> above_arena_j = {-1.4784882704364222, -1.4564135831645508, -1.3549933433532715, -1.900963922540182, 1.5698461532592773, 0.07291722297668457};
    std::vector<double> above_arena_tcp = {-0.11923967663343167, -0.6038857139939887, 0.8587092326066262, 0.03116446178699657, -3.1414255610877717, 5.4721393488575565e-05};
    std::vector<double> out_of_camera_j_left = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};
    std::vector<double> out_of_camera_j = {0.39556360244750977, -1.7887522182860316, -0.16179800033569336, -1.654752870599264, -0.1336286703692835, -0.3313959280597132};
    std::vector<double> out_of_camera_tcp = {0.4659405959492545, -0.11822489548604821, 1.4235970963343239, 0.983483347595748, -1.6618163551764011, 1.9846161648157994};
    std::vector<double> out_of_camera_tcp_left = {-0.38526563540433073, -0.17874544439624024, 1.410993848749974, -1.1560803223072715, -1.0641689998178403, 0.4691507235384074};

    std::vector<double> ramp_shelf = {0.5703521713346591, 0.2568950997864926, 1.010907787848643, 3.141519, 0.0, 0.0};
    std::vector<double> clear_off_shelf_tcp = {0.6230085369259406, -0.06987777070668345, 1.0243170331168634, 3.035680637918934, -0.8049897476367348, 0.005334740899866166};
    std::vector<double> clear_off_shelf_j = {0.1702866554260254, -1.6165830097594203, -0.871924877166748, -2.2221275768675746, 1.5681209564208984, -0.8813431898700159};
    std::vector<double> current_ramp_tcp;

    f32 robot_speed = 1.1;
    f32 robot_acc = 1.1;

    std::thread virtual_robot_thread = std::thread(&sync_virtual_robot_thread, &robot_receive, control_state, joint_position, sync_virtual_robot);

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));


        while (!queue->empty()){
            int action = queue->pop();  

            control_state->last_action = action;

            if (action == GoHome) {
                robot_control.moveJ(out_of_camera_j, 0.8, 0.6, true);  
            }
            if (action == GoHomeLeft) {
                robot_control.moveJ(out_of_camera_j_left, 0.8, 0.6, true);  
            }
            if (action == GoAboveArena) {
                robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
            }

            if (action == OpenGripper) {
                gripper.move(140);
            }
            if (action == CloseGripper) {
                gripper.close();
            }

            if (action == StopJ) {
                robot_control.stopJ(1.0);
            }

            if (action == GrabBall) {    
                // move to ball location 
                std::vector<double> ball_tcp = {-0.09592771218895824, 0.2806866730425414, 1.0315239613763585, -2.5221402329340226, 0.1838843948071184, -0.16709947329660702};
                std::vector<double> ball_to_dispenser = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

                std::vector<double> dispenser_tcp;
                for (int i = 0; i < ball_tcp.size(); i++)
                    dispenser_tcp.push_back(ball_tcp[i] + ball_to_dispenser[i]);
                       
                std::vector<double> out_of_camera_j_left_path(out_of_camera_j_left.begin(), out_of_camera_j_left.end());
                std::vector<double> dispenser_tcp_path(dispenser_tcp.begin(), dispenser_tcp.end());
                std::vector<double> ball_tcp_path(ball_tcp.begin(), ball_tcp.end());

                out_of_camera_j_left_path.push_back(1.2);
                out_of_camera_j_left_path.push_back(1.2);
                out_of_camera_j_left_path.push_back(0);

                dispenser_tcp_path.push_back(0.8);
                dispenser_tcp_path.push_back(0.6);
                dispenser_tcp_path.push_back(0);

                ball_tcp_path.push_back(0.8);
                ball_tcp_path.push_back(0.6);
                ball_tcp_path.push_back(0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_left_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, dispenser_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_tcp_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
   
                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
                above_arena_j_path.push_back(1.2);
                above_arena_j_path.push_back(1.2);
                above_arena_j_path.push_back(0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, dispenser_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == GetNewBall) {    
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 70);
                }
                // move to ball location 
                std::vector<double> ball_tcp = {-0.09592771218895824, 0.2806866730425414, 1.0315239613763585, -2.5221402329340226, 0.1838843948071184, -0.16709947329660702};
                std::vector<double> ball_to_dispenser = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

                std::vector<double> dispenser_tcp;
                for (int i = 0; i < ball_tcp.size(); i++)
                    dispenser_tcp.push_back(ball_tcp[i] + ball_to_dispenser[i]);
                       
                std::vector<double> out_of_camera_j_left_path = make_path_entry(out_of_camera_j_left, robot_speed, robot_acc, 0);
                std::vector<double> dispenser_tcp_path = make_path_entry(dispenser_tcp, robot_speed, robot_acc, 0);
                std::vector<double> ball_tcp_path = make_path_entry(ball_tcp, 0.8, 0.8, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_left_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, dispenser_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_tcp_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
   
                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }


                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

                // std::vector<double> above_ramp_t = current_ramp_tcp;
                // above_ramp_t[0] = robot_ball_tcp->x;
                // above_ramp_t[1] = robot_ball_tcp->y;
                // above_ramp_t[2] = 0.65;
                // std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);

                std::vector<double> drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = 0.65;
                std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);


                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, dispenser_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
                control_state->robot_state = 3;
                *button_press = -1;
            }

            if (action == ButtonBallPrepare)
            {
                control_state->robot_state = 4;
                // go down and then open gripper 
                // std::vector<double> drop_ball_t = current_ramp_tcp;
                // drop_ball_t[0] = robot_ball_tcp->x;
                // drop_ball_t[1] = robot_ball_tcp->y;
                // drop_ball_t[2] = 0.42;

                std::vector<double> drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = 0.65;

                ur_rtde::Path path;
                std::vector<double> drop_ball_t_path = make_path_entry(drop_ball_t, robot_speed, robot_acc, 0);
                std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);
                
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }


            if (action == ButtonBallDrop)
            {
                // go down and then open gripper 
                // std::vector<double> drop_ball_t = current_ramp_tcp;
                // drop_ball_t[0] = robot_ball_tcp->x;
                // drop_ball_t[1] = robot_ball_tcp->y;
                // drop_ball_t[2] = 0.42;

                std::vector<double> drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = 0.65;

                std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                               
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 70);
                }

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }

                if (!control_state->stop) {
                    moveJ_async(&robot_control, control_state, out_of_camera_j_left, robot_speed, robot_acc);
                }
                control_state->robot_state=1;
            }

            if (action == ButtonBallRetract)
            {
                // go down and then open gripper 
                // std::vector<double> drop_ball_t = current_ramp_tcp;
                // drop_ball_t[0] = robot_ball_tcp->x;
                // drop_ball_t[1] = robot_ball_tcp->y;
                // drop_ball_t[2] = 0.42;

                std::vector<double> drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = 0.65;

                std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                               
                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == GrabRampShelf) {
                std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);
                std::vector<double> above_ramp_shelf = ramp_shelf;
                above_ramp_shelf[2] = above_ramp_shelf[2] + 0.1;
                std::vector<double> above_ramp_shelf_path = make_path_entry(above_ramp_shelf, robot_speed, robot_acc, 0);
                std::vector<double> ramp_shelf_path = make_path_entry(ramp_shelf, 0.8, 0.6, 0);
                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_shelf_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ramp_shelf_path});

                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                std::vector<double> above_ramp_shelf_low = ramp_shelf; 
                above_ramp_shelf_low[2] = above_ramp_shelf_low[2] + 0.02;
                std::vector<double> above_ramp_shelf_low_path = make_path_entry(above_ramp_shelf_low, 0.8, 0.6, 0);
                std::vector<double> clear_off_shelf_tcp_path = make_path_entry(clear_off_shelf_tcp, robot_speed, robot_acc, 0);
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_low_path});
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, clear_off_shelf_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }
            if (action == PutRampShelf){
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);
                std::vector<double> clear_off_shelf_j_path = make_path_entry(clear_off_shelf_j, robot_speed, robot_acc, 0);
                std::vector<double> above_ramp_shelf_low = ramp_shelf; 
                above_ramp_shelf_low[2] = above_ramp_shelf_low[2] + 0.02;
                std::vector<double> above_ramp_shelf_low_path = make_path_entry(above_ramp_shelf_low, robot_speed, robot_acc, 0);

                std::vector<double> ramp_shelf_slight_up = ramp_shelf;
                ramp_shelf_slight_up[2] = ramp_shelf_slight_up[2] + 0.005;
                std::vector<double> ramp_shelf_path = make_path_entry(ramp_shelf_slight_up, 0.8, 0.6, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, clear_off_shelf_j_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_low_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ramp_shelf_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                std::vector<double> above_ramp_shelf = ramp_shelf; 
                above_ramp_shelf[2] = above_ramp_shelf[2] + 0.1;
                std::vector<double> above_ramp_shelf_path = make_path_entry(above_ramp_shelf, 0.8, 0.6, 0);
                std::vector<double> out_of_camera_j_path = make_path_entry(out_of_camera_j, robot_speed, robot_acc, 0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == PlaceRampAt) {
                std::vector<double> pick_tcp = above_arena_tcp;
                pick_tcp[0] = robot_tcp_pos->x;
                pick_tcp[1] = robot_tcp_pos->y;
                pick_tcp[2] = 0.50148;
                std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
                pick_tcp = robot_control.poseTrans(pick_tcp, relative_p);
                std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);
                
                // slowly move down 
                std::vector<double> pick_tcp_low = pick_tcp;
                pick_tcp_low[2] = 0.329047;
                current_ramp_tcp = pick_tcp_low;
                std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, robot_speed, robot_acc, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, pick_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                std::vector<double> out_of_camera_j_left_path = make_path_entry(out_of_camera_j_left, robot_speed, robot_acc, 0);
                // move up and then go home 
                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_left_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == ReplaceObject) {
                // grab ramp from old location 
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                std::vector<double> pick_tcp = current_ramp_tcp;
                pick_tcp[2] = 0.50148;
                std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);

                // go to above arena location, then go to above ramp
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);
                
                // slowly move down 
                std::vector<double> pick_tcp_low = pick_tcp;
                pick_tcp_low[2] = 0.329047;
                std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
                
                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                // put ramp in new location  
                std::vector<double> pick_tcp_path_zero_orien = pick_tcp;
                pick_tcp_path_zero_orien[2] = 0.429047;
                pick_tcp_path_zero_orien[3] = 0;
                pick_tcp_path_zero_orien[4] = -3.1415415898433214;
                pick_tcp_path_zero_orien[5] = 0;
                std::vector<double> pick_tcp_path_zero_orien_path = make_path_entry(pick_tcp_path_zero_orien, 0.8, 0.6, 0);

                // new location 
                std::vector<double> place_tcp = pick_tcp_path_zero_orien;
                place_tcp[0] = robot_tcp_pos->x;
                place_tcp[1] = robot_tcp_pos->y;
                std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
                place_tcp = robot_control.poseTrans(place_tcp, relative_p);
                std::vector<double> place_tcp_path = make_path_entry(place_tcp, 0.8, 0.6, 0);
                                
                // slowly move down 
                std::vector<double> place_tcp_low = place_tcp;
                place_tcp_low[2] = 0.329047;
                current_ramp_tcp = place_tcp_low;
                std::vector<double> place_tcp_low_path = make_path_entry(place_tcp_low, 0.8, 0.6, 0);

                ur_rtde::Path path1;
                path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path_zero_orien_path});
                path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_path});
                path1.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_low_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path1);
                }

                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                // get out of the way
                std::vector<double> out_of_camera_j_left_path = make_path_entry(out_of_camera_j_left, robot_speed, robot_acc, 0);
                // move up and then go home 
                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_left_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }
            
            if (action == PickUpRampAt) {
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                std::vector<double> pick_tcp = current_ramp_tcp;
                pick_tcp[2] = 0.50148;
                std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);

                // go to above arena location, then go to above ramp
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);
                
                // slowly move down 
                std::vector<double> pick_tcp_low = pick_tcp;
                pick_tcp_low[2] = 0.329047;
                std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
                
                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                
                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == PlaceBallArena){
                std::vector<double> drop_ball_t; 

                if (control_state->ball_idx % 3 == 0) {
                    drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 1) {
                    drop_ball_t = {0.2984940147755882, -0.894954424454769, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 2) {
                    drop_ball_t = {-0.2531783182345712, -0.9224159826986098, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                }

                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.1;

                ur_rtde::Path path;
                double velocity = 0.8;
                double acceleration = 0.6;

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

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }
            if (action == GiveBall) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {-0.0635713424665221, -0.8148690704010203, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};

                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.1;

                ur_rtde::Path path;
                double velocity = 0.8;
                double acceleration = 0.6;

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

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }

            if (action == PickUpRamp) {
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                // go to above arena location, then go to above ramp
                std::vector<double> above_arena_j_path = make_path_entry(above_arena_j, 0.8, 0.6, 0);

                std::vector<double> pick_tcp = above_arena_tcp;
                pick_tcp[0] = robot_tcp_pos->x;
                pick_tcp[1] = robot_tcp_pos->y;
                pick_tcp[2] = 0.50148;
                std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *robot_tcp_rz};
                pick_tcp = robot_control.poseTrans(pick_tcp, relative_p);
                std::vector<double> pick_tcp_path = make_path_entry(pick_tcp, 0.8, 0.6, 0);
                
                // slowly move down 
                std::vector<double> pick_tcp_low = pick_tcp;
                pick_tcp_low[2] = 0.329047;
                std::vector<double> pick_tcp_low_path = make_path_entry(pick_tcp_low, 0.8, 0.6, 0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_low_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
                
                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, pick_tcp_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                
                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == PickUpBall) {
                // it should take inputs from vision, right now just hard coded to test registration
                // gripper go to 70, move to above arena, use the tcp of the ball to pick up the ball 
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 70);
                }

                // need to check if it is a valid location before using object_tcp
                print_vec(*robot_tcp_pos);
                std::vector<double> object_tcp = {robot_tcp_pos->x, robot_tcp_pos->y, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                std::vector<double> above_object = object_tcp;
                above_object[2] = above_object[2] + 0.10;

                ur_rtde::Path path;
                std::vector<double> object_tcp_path(object_tcp.begin(), object_tcp.end());
                object_tcp_path.push_back(0.8);
                object_tcp_path.push_back(0.8);
                object_tcp_path.push_back(0);
                std::vector<double> above_object_path(above_object.begin(), above_object.end());
                above_object_path.push_back(0.8);
                above_object_path.push_back(0.8);
                above_object_path.push_back(0);
                std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
                above_arena_j_path.push_back(0.8);
                above_arena_j_path.push_back(0.8);
                above_arena_j_path.push_back(0);

                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_object_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, object_tcp_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

                // gripper close
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_object_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }
            if (action == PlaceBallRamp) {

                std::vector<double> drop_ball_t = current_ramp_tcp;
                drop_ball_t[0] = robot_ball_tcp->x;
                drop_ball_t[1] = robot_ball_tcp->y;
                drop_ball_t[2] = robot_ball_tcp->z;
                //drop_ball_t[2] = 0.4103820686976264;
                
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.15;

                ur_rtde::Path path;
                std::vector<double> drop_ball_t_path = make_path_entry(drop_ball_t, 0.5, 0.5, 0);
                std::vector<double> above_ramp_t_path = make_path_entry(above_ramp_t, robot_speed, robot_acc, 0);
                
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, drop_ball_t_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }
            if (action == PlaceBallRampRight) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {0.5441168178563583, -0.6831037447872875, 0.4203820686976264, 1.4208619237049016, 2.801838819076234, -1.659467504756093e-05};
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.6;
                double acceleration = 1.6;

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

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }

            if (action == PlaceBallRampLeft) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {-0.6124250527604702, -0.5930818275370264, 0.4203820686976264, -1.1915070871291948, 2.9068254620867546, 0.00010283973105144961};

                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.6;
                double acceleration = 1.6;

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

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }
            }

            if (action == DropBall) {               
                std::vector<double> above_ramp_t = robot_receive.getActualTCPPose();
                above_ramp_t[2] = above_ramp_t[2] + 0.15;

                std::vector<double> above_ramp_t_path;
                for (int i = 0; i < above_ramp_t.size(); i++)
                    above_ramp_t_path.push_back(above_ramp_t[i]);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0);

                std::vector<double> above_arena_j_path;
                for (int i = 0; i < above_arena_j.size(); i++)
                    above_arena_j_path.push_back(above_arena_j[i]);
                above_arena_j_path.push_back(1.2);
                above_arena_j_path.push_back(1.2);
                above_arena_j_path.push_back(0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                               
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 70);
                }

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

                if (!control_state->stop) {
                    moveJ_async(&robot_control, control_state, out_of_camera_j_left, 1.2, 1.2);
                }
            }

            if (action == MoveRampLeft) {
                gripper.move(140);
                gripper.waitForMotionComplete();
                std::vector<double> obstacle_state_0 = {0.5441168178563583, -0.6831037447872875, 0.33033822658734835, 1.4208619237049016, 2.801838819076234, -1.659467504756093e-05};
                std::vector<double> obstacle_state_1 = {-0.6102562652192847, -0.5899235378479807, 0.3302098862905253, -1.2668802171023967, 2.855494475394307, 0.019677572191730903};

                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j_left);
                gripper.move(70);
                gripper.waitForMotionComplete();

            }

            if (action == MoveRampRight) {
                gripper.move(140);
                gripper.waitForMotionComplete();
                std::vector<double> obstacle_state_0 = {-0.6124250527604702, -0.5930818275370264, 0.3302098862905253, -1.1915070871291948, 2.9068254620867546, 0.00010283973105144961};
                std::vector<double> obstacle_state_1 = {0.5441168178563583, -0.6831037447872875, 0.33033822658734835, 1.4208619237049016, 2.801838819076234, -1.659467504756093e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j_left);
                gripper.move(70);
                gripper.waitForMotionComplete();

            }

        }
    }
    
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}
