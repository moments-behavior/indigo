#include "robot_control.h"


void bumblebee_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue, vec3* robot_tcp_pos, float* robot_tcp_rz) 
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
    gripper.setForce(0.3);
    gripper.setSpeed(0.5);
    gripper.move(70);

    std::vector<double> out_of_camera_j = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};
    std::vector<double> above_arena_j = {-1.6720612684832972, -1.6549965343871058, -1.0952343940734863, -1.9624201260008753, 1.5720131397247314, -0.11925918260683233};
    std::vector<double> above_arena_tcp = {-0.24419291457662437, -0.6780589605438939, 0.8930786127654282, -0.026994791988064894, 3.1414753599294585, -5.3915252546382076e-05};

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()) {
            int action = queue->pop();   
            if (action == GoHome)
            {
                if (!control_state->stop) {
                    moveJ_async(&robot_control, control_state, out_of_camera_j, 1.2, 1.0);
                }
            }
            if (action == OpenGripper) {
                gripper.move(70);
            }
            if (action == CloseGripper) {
                gripper.close();
            }

            if (action == InitialObstacleLocation) {

                if (!control_state->stop) {
                    moveJ_async(&robot_control, control_state, above_arena_j, 1.2, 1.0);
                }

                // move above the obstacle
                // std::vector<double> obstacle_state_0 = {-0.335651710530878, -0.9300521266429088, 0.3253945283673697, -0.9581045723043471, 2.991928097769146, -8.252610221622789e-05};

                std::vector<double> obstacle_state_0 = {-0.335651710530878, -0.9300521266429088, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> above_obstacle = obstacle_state_0;
                above_obstacle[2] = above_obstacle[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.0;
                double acceleration = 1.0;

                std::vector<double> obstacle_state_0_path;
                std::vector<double> above_obstacle_path;

                for (int i = 0; i < obstacle_state_0.size(); i++)
                    obstacle_state_0_path.push_back(obstacle_state_0[i]);
                obstacle_state_0_path.push_back(velocity);
                obstacle_state_0_path.push_back(acceleration);
                obstacle_state_0_path.push_back(0);

                for (int i = 0; i < above_obstacle.size(); i++)
                    above_obstacle_path.push_back(above_obstacle[i]);
                above_obstacle_path.push_back(0.5);
                above_obstacle_path.push_back(0.5);
                above_obstacle_path.push_back(0);

                path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_obstacle_path});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, obstacle_state_0_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path);
                }

            }

            if (action == EndOfIdentification) {

                // move above the obstacle
                std::vector<double> obstacle_state_0 = {-0.335651710530878, -0.9300521266429088, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> above_obstacle = obstacle_state_0;
                above_obstacle[2] = above_obstacle[2] + 0.15;

                std::vector<double> above_obstacle_path;
                for (int i = 0; i < above_obstacle.size(); i++)
                    above_obstacle_path.push_back(above_obstacle[i]);
                above_obstacle_path.push_back(0.5);
                above_obstacle_path.push_back(0.5);
                above_obstacle_path.push_back(0);


                double velocity = 1.0;
                double acceleration = 1.0;
                std::vector<double> home_path;
                for (int i = 0; i < above_arena_j.size(); i++)
                    home_path.push_back(above_arena_j[i]);
                home_path.push_back(velocity);
                home_path.push_back(acceleration);
                home_path.push_back(0);

                ur_rtde::Path path3;
                path3.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_obstacle_path});
                path3.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, home_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path3);
                }

                if (!control_state->stop) {
                    moveJ_async(&robot_control, control_state, out_of_camera_j, 1.2, 1.0);
                }
            }

            if (action == ObstacleMoveRight) {
                // move to ball location 
                std::vector<double> obstacle_state_0 = {-0.335651710530878, -0.9300521266429088, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> obstacle_state_1 = {-0.1932197515234508, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }

            if (action == ObstacleMoveForward) {
                // move to ball location 
                std::vector<double> obstacle_state_0 = {-0.1932197515234508, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> obstacle_state_1 = {0.03244179882654477, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }

            if (action == ObstacleMoveBack) {
                // move to ball location 
                std::vector<double> obstacle_state_0 = {0.03244179882654477, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> obstacle_state_1 = {-0.1932197515234508, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }

            if (action == ObstacleMoveLeft) {
                // move to ball location 
                std::vector<double> obstacle_state_0 = {-0.1932197515234508, -1.0956405535902827, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                std::vector<double> obstacle_state_1 = {-0.335651710530878, -0.9300521266429088, 0.3253945283673697, 9.40848032383612e-05, -3.1415603288814262, 6.561394393607303e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }

            if (action == GoAboveArena) {
                robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
            }

            if (action == GrabBall) {    
                // move to ball location 
                std::vector<double> ball_tcp = {-0.09703697741133352, 0.2800309524622899, 1.0346778081705243, -2.522254245935718, 0.18379531249136685, -0.16701885830780475};
                std::vector<double> ball_to_dispenser = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};
                std::vector<double> dispenser_tcp;
                for (int i = 0; i < ball_tcp.size(); i++)
                    dispenser_tcp.push_back(ball_tcp[i] + ball_to_dispenser[i]);
                
                std::vector<double> out_of_camera_j_path(out_of_camera_j.begin(), out_of_camera_j.end());
                std::vector<double> dispenser_tcp_path(dispenser_tcp.begin(), dispenser_tcp.end());
                std::vector<double> ball_tcp_path(ball_tcp.begin(), ball_tcp.end());

                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(0);

                dispenser_tcp_path.push_back(0.8);
                dispenser_tcp_path.push_back(0.6);
                dispenser_tcp_path.push_back(0);

                ball_tcp_path.push_back(0.8);
                ball_tcp_path.push_back(0.6);
                ball_tcp_path.push_back(0);

                ur_rtde::Path path;
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});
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
                std::cout << std::endl;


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

            if (action == GiveBall) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {-0.24649784220928028, -0.6780627286027529, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};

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

            if (action == PlaceBallArena){
                std::vector<double> drop_ball_t; 

                if (control_state->ball_idx % 3 == 0) {
                    drop_ball_t = {-0.24649784220928028, -0.6780627286027529, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 1) {
                    drop_ball_t = {0.0705168526140191, -0.9471308214930286, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 2) {
                    drop_ball_t = {0.11921673117690186, -0.7470871872165807, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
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

            if (action == DropBall) {               
                std::vector<double> above_ramp_t = robot_receive.getActualTCPPose();
                above_ramp_t[2] = above_ramp_t[2] + 0.1;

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
                    moveJ_async(&robot_control, control_state, out_of_camera_j, 1.2, 1.2);
                }
            }


        }
    }
    
    robot_control.stopScript();
    printf("Robot thread exit\n");
}
