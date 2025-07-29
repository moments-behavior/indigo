#ifndef ROBOTPRIMITIVES
#define ROBOTPRIMITIVES

#include "global.h"
#include "robot_base.h"
#include "robot_control.h"
#include "robot_gripper.h"

void tcp_from(RTDEControlInterface *robot_control, double *to_tcp,
              double *from_tcp, vec3 xyz, f32 rz, bool skip_z = false) {
    memcpy(to_tcp, from_tcp, 6 * sizeof(double));
    to_tcp[0] = xyz.x;
    to_tcp[1] = xyz.y;
    if (!skip_z) {
        to_tcp[2] = xyz.z;
    }

    std::vector<double> to_tcp_vector(to_tcp, to_tcp + 6);

    std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, rz};
    to_tcp_vector = robot_control->poseTrans(to_tcp_vector, relative_p);

    for (int i = 0; i < 6; i++) {
        to_tcp[i] = to_tcp_vector[i];
    }
}

void sync_virtual_robot_thread(RTDEReceiveInterface *robot_receive,
                               RobotGripper *robot_gripper,
                               double *joint_position, RobotData *robot) {
    while (robot->control_state.activate) {
        if (robot->sync_virtual_robot) {
            std::vector<double> current_pos = robot_receive->getActualQ();
            for (int i = 0; i < current_pos.size(); i++) {
                joint_position[i] = current_pos[i];
            }

            if (!robot->control_state.offline_mode) {
                joint_position[6] = robot_gripper->get_position_from_robot();
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

// void grab_board(RTDEControlInterface *robot_control, RobotGripper *gripper,
// ControlState *control_state,
//                double *out_of_camera_j_low, double *grab_board_j, f32
//                robot_speed, f32 robot_acc)
// {
//     if (!control_state->stop)
//     {
//         gripper->open_sync(control_state, 140);
//     }
//     PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ,
//     PathEntry::PositionJoints, robot_speed, robot_acc, 0}; PathPoint p2 =
//     {grab_board_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed,
//     robot_acc, 0};

//     std::vector<PathPoint> path0_pts = {p1, p2};
//     Path path0 = create_a_path(path0_pts);

//     if (!control_state->stop)
//     {
//         move_path_async(robot_control, control_state, path0);
//     }
// }

void grab_jet_board(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, double *out_of_camera_j_low,
                    double *grab_jet_board_j, double *remove_jet_board_j,
                    double *jet_board_clean_j, double *jet_board_init_j,
                    f32 robot_speed, f32 robot_acc) {
    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    PathPoint p1 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};
    PathPoint p2 = {
        remove_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,        robot_acc,        0};
    PathPoint p3 = {
        grab_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    // close gripper
    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    PathPoint p4 = {
        remove_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,        robot_acc,        0};
    PathPoint p5 = {
        jet_board_clean_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,       robot_acc,        0};
    PathPoint p6 = {
        jet_board_init_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
    calib_state = CalibWaitNext;
}

void ball_movement(RTDEControlInterface *robot_control, RobotGripper *gripper,
                   ControlState *control_state,
                   double (*robot_stop_locations_tcp)[6], int rows,
                   f32 robot_speed, f32 robot_acc) {

    for (int i = 0; i < rows; i++) {
        std::cout << i << std::endl;
        PathPoint p1 = {robot_stop_locations_tcp[i],
                        PathEntry::MoveL,
                        PathEntry::PositionTcpPose,
                        robot_speed,
                        robot_acc,
                        0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);
        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
        calib_state = CalibPoseReached;
        while (calib_state != CalibNextPose) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    calib_state = CalibDone;
}

void board_movement(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state,
                    double (*robot_stop_locations_tcp)[6], int rows,
                    f32 robot_speed, f32 robot_acc) {

    robot_control->setPayload(1.35);
    for (int i = 0; i < rows; i++) {
        std::cout << i << std::endl;
        PathPoint p1 = {robot_stop_locations_tcp[i],
                        PathEntry::MoveJ,
                        PathEntry::PositionTcpPose,
                        robot_speed,
                        robot_acc,
                        0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);
        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
        // add count down
        int count = 1;
        while (count > 0) {
            std::cout << count << " seconds remaining..." << std::endl;
            std::this_thread::sleep_for(
                std::chrono::seconds(1)); // Pause for 1 second
            count--;
        }
        calib_state = CalibPoseReached;

        while (true) {
            if (calib_state == CalibNextPose) {
                break;
            } else if (calib_state == CalibAbort) {
                std::cout << "Calibration aborted. Exiting loop." << std::endl;
                i = rows;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    robot_control->setPayload(0.92);
    calib_state = CalibDone;
}

void put_jet_board_back(RTDEControlInterface *robot_control,
                        RobotGripper *gripper, ControlState *control_state,
                        double *out_of_camera_j_low, double *grab_jet_board_j,
                        double *remove_jet_board_j, double *jet_board_clean_j,
                        double *jet_board_init_j, f32 robot_speed,
                        f32 robot_acc) {

    PathPoint p1 = {
        jet_board_init_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,      robot_acc,        0};
    PathPoint p2 = {
        jet_board_clean_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,       robot_acc,        0};
    PathPoint p3 = {
        remove_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,        robot_acc,        0};
    PathPoint p4 = {
        grab_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    // open gripper
    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    PathPoint p5 = {
        remove_jet_board_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,        robot_acc,        0};
    PathPoint p6 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
    calib_state = CalibIdle;
}

void grab_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, double *out_of_camera_j_low,
               double *ball_to_dispenser_tcp, double *ball_tcp,
               double *above_arena_j, f32 robot_speed, f32 robot_acc) {

    double dispenser_tcp[6];
    for (u32 i = 0; i < 6; i++) {
        dispenser_tcp[i] = ball_tcp[i] + ball_to_dispenser_tcp[i];
    }

    PathPoint p1 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};
    PathPoint p2 = {dispenser_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose,
                    robot_speed,   robot_acc,        0};
    PathPoint p3 = {ball_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    PathPoint p4 = {dispenser_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed,   robot_acc,        0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveL, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void go_above_arena(RTDEControlInterface *robot_control,
                    RTDEReceiveInterface *robot_receive,
                    ControlState *control_state, double *above_arena_j,
                    f32 robot_speed, f32 robot_acc) {
    // check if robots is near home
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i = 0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - above_arena_j[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {
            above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
            robot_speed,   robot_acc,        0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void go_home(RTDEControlInterface *robot_control,
             RTDEReceiveInterface *robot_receive, ControlState *control_state,
             double *out_of_camera_j_low, f32 robot_speed, f32 robot_acc) {
    // check if robots is near home
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i = 0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - out_of_camera_j_low[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {
            out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
            robot_speed,         robot_acc,        0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void camera_calib_init(RTDEControlInterface *robot_control,
             RTDEReceiveInterface *robot_receive, RobotGripper *gripper, ControlState *control_state,
             double *initial_calib_j, f32 robot_speed, f32 robot_acc) {
    // check if robots is near home
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i = 0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - initial_calib_j[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {
            initial_calib_j, PathEntry::MoveJ, PathEntry::PositionJoints,
            robot_speed,         robot_acc,        0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }
}

void give_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, RobotTCP *robot_tcp,
               double *current_object_tcp, double *above_arena_tcp,
               f32 robot_speed, f32 robot_acc) {

    memcpy(current_object_tcp, above_arena_tcp, 6 * sizeof(double));
    current_object_tcp[0] = robot_tcp->pos.x;
    current_object_tcp[1] = robot_tcp->pos.y;
    current_object_tcp[2] = robot_tcp->pos.z;
    // std::cout << current_object_tcp[2] << std::endl;

    double drop_ball_tcp_up[6];
    memcpy(drop_ball_tcp_up, current_object_tcp, sizeof(drop_ball_tcp_up));
    drop_ball_tcp_up[2] += 0.1;

    PathPoint p1 = {
        drop_ball_tcp_up, PathEntry::MoveJ, PathEntry::PositionTcpPose,
        robot_speed,      robot_acc,        0};
    PathPoint p2 = {
        current_object_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,        robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }   
}

void drop_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, double *current_tcp,
               double *above_arena_j, double *out_of_camera_j_low,
               f32 robot_speed, f32 robot_acc) {
    double drop_ball_tcp_up[6];
    memcpy(drop_ball_tcp_up, current_tcp, sizeof(drop_ball_tcp_up));
    drop_ball_tcp_up[2] = drop_ball_tcp_up[2] + 0.1;

    PathPoint p1 = {
        drop_ball_tcp_up, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,      robot_acc,        0};
    PathPoint p2 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p3 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }
}

void grab_object_floor(RTDEControlInterface *robot_control,
                       RobotGripper *gripper, ControlState *control_state,
                       double *out_of_camera_j_low, double *above_ramp_high_j,
                       double *object_floor_tcp, double *above_arena_j,
                       f32 robot_speed, f32 robot_acc) {
    double above_ramp_tcp[6];
    memcpy(above_ramp_tcp, object_floor_tcp, sizeof(above_ramp_tcp));
    above_ramp_tcp[2] += 0.1;

    PathPoint p1 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};
    // PathPoint p2 = {above_ramp_high_j, PathEntry::MoveJ,
    // PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p3 = {
        above_ramp_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};
    PathPoint p4 = {
        object_floor_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    PathPoint p5 = {
        above_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};
    PathPoint p6 = {
        above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,       robot_acc,        0};
    PathPoint p7 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p5, p6, p7};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void put_object_floor(RTDEControlInterface *robot_control,
                      RobotGripper *gripper, ControlState *control_state,
                      double *out_of_camera_j_low, double *above_ramp_high_j,
                      double *ramp_floor_tcp, double *above_arena_j,
                      f32 robot_speed, f32 robot_acc) {
    double above_ramp_tcp[6];
    memcpy(above_ramp_tcp, ramp_floor_tcp, sizeof(above_ramp_tcp));
    above_ramp_tcp[2] += 0.1;

    PathPoint p1 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};
    // PathPoint p2 = {above_ramp_high_j, PathEntry::MoveJ,
    // PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p3 = {
        above_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};
    PathPoint p4 = {
        ramp_floor_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    PathPoint p5 = {
        above_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};
    PathPoint p6 = {
        above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,       robot_acc,        0};
    PathPoint p7 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p5, p6, p7};
    Path path1 = create_a_path(path1_pts);
    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void pick_up_object(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, double *above_arena_j,
                    double *current_ramp_tcp, f32 robot_speed, f32 robot_acc) {
    // grab ramp from old location
    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p2 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p3 = {pick_tcp2,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    PathPoint p4 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);
    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void grab_ball_vision(RTDEControlInterface *robot_control,
                      RobotGripper *gripper, ControlState *control_state,
                      double *out_of_camera_j_low, vec3 ball_pos,
                      double *above_arena_tcp, f32 robot_speed, f32 robot_acc) {

    double ball_tcp[6];
    tcp_from(robot_control, ball_tcp, above_arena_tcp, ball_pos, 0, false);

    double above_ball_tcp[6];
    vec3 above_ball_pos = {ball_pos.x, ball_pos.y, ball_pos.z + 0.1};
    tcp_from(robot_control, above_ball_tcp, above_arena_tcp, above_ball_pos, 0,
             false);

    PathPoint p1 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    PathPoint p2 = {
        above_arena_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,     robot_acc,        0};

    PathPoint p3 = {
        above_ball_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,    robot_acc,        0};

    PathPoint p4 = {ball_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    std::vector<PathPoint> path1_pts = {p3, p2, p1};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }
}

void place_object_at(RTDEControlInterface *robot_control, RobotGripper *gripper,
                     ControlState *control_state, RobotTCP *robot_tcp,
                     double *current_ramp_tcp, double *out_of_camera_j_low,
                     double *above_arena_j, double *above_arena_tcp,
                     f32 robot_speed, f32 robot_acc) {
    tcp_from(robot_control, current_ramp_tcp, above_arena_tcp, robot_tcp->pos,
             robot_tcp->rz);

    double pick_tcp[6];
    memcpy(pick_tcp, current_ramp_tcp, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p2 = {pick_tcp,    PathEntry::MoveJ, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p3 = {
        current_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    PathPoint p4 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    // PathPoint p6 = {out_of_camera_j_low, PathEntry::MoveJ,
    // PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void place_object_at_then_home(RTDEControlInterface *robot_control,
                               RobotGripper *gripper,
                               ControlState *control_state, RobotTCP *robot_tcp,
                               double *current_ramp_tcp,
                               double *out_of_camera_j_low,
                               double *above_arena_j, double *above_arena_tcp,
                               f32 robot_speed, f32 robot_acc) {
    tcp_from(robot_control, current_ramp_tcp, above_arena_tcp, robot_tcp->pos,
             robot_tcp->rz);

    double pick_tcp[6];
    memcpy(pick_tcp, current_ramp_tcp, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p2 = {pick_tcp,    PathEntry::MoveJ, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p3 = {
        current_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose,
        robot_speed,      robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    PathPoint p4 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p6 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }
}

void place_ball_ramp(RTDEControlInterface *robot_control, RobotGripper *gripper,
                     ControlState *control_state, RobotTCP *robot_tcp,
                     double *drop_ball_tcp, double *above_arena_tcp,
                     f32 robot_speed, f32 robot_acc) {
    tcp_from(robot_control, drop_ball_tcp, above_arena_tcp, robot_tcp->pos,
             robot_tcp->rz);

    double above_drop_ball_tcp[6];
    memcpy(above_drop_ball_tcp, drop_ball_tcp, 6 * sizeof(double));
    above_drop_ball_tcp[2] = above_drop_ball_tcp[2] + 0.15;

    PathPoint p1 = {
        above_drop_ball_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose,
        robot_speed,         robot_acc,        0};
    PathPoint p2 = {drop_ball_tcp,
                    PathEntry::MoveL,
                    PathEntry::PositionTcpPose,
                    0.7,
                    0.7,
                    0};

    std::vector<PathPoint> path0_pts = {p1, p2};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }
}

void replace_object(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, RobotTCP *robot_tcp,
                    double *current_ramp_tcp, double *out_of_camera_j_low,
                    double *above_arena_j, double *above_arena_tcp,
                    f32 robot_speed, f32 robot_acc) {

    // grab ramp from old location
    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p2 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p3 = {pick_tcp2,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    // put ramp in new location
    double pick_tcp_path_zero_orien[6];
    pick_tcp_path_zero_orien[0] = pick_tcp2[0];
    pick_tcp_path_zero_orien[1] = pick_tcp2[1];
    pick_tcp_path_zero_orien[2] = pick_tcp2[2] + 0.08;
    pick_tcp_path_zero_orien[3] = 0;
    pick_tcp_path_zero_orien[4] = -3.1415415898433214;
    pick_tcp_path_zero_orien[5] = 0;

    // new location
    double place_tcp2[6];
    tcp_from(robot_control, place_tcp2, pick_tcp_path_zero_orien,
             robot_tcp->pos, robot_tcp->rz);
    memcpy(current_ramp_tcp, place_tcp2, 6 * sizeof(double));

    double place_tcp[6];
    memcpy(place_tcp, place_tcp2, 6 * sizeof(double));
    place_tcp[2] = pick_tcp_path_zero_orien[2];

    PathPoint p4 = {pick_tcp_path_zero_orien,
                    PathEntry::MoveL,
                    PathEntry::PositionTcpPose,
                    robot_speed,
                    robot_acc,
                    0};
    PathPoint p5 = {place_tcp,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p6 = {place_tcp2,  PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    // get out of the way
    PathPoint p7 = {place_tcp,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p8 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    // PathPoint p9 = {out_of_camera_j_low, PathEntry::MoveJ,
    // PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path2_pts = {p7, p8};
    Path path2 = create_a_path(path2_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path2);
    }
}

void replace_object_then_home(RTDEControlInterface *robot_control,
                              RobotGripper *gripper,
                              ControlState *control_state, RobotTCP *robot_tcp,
                              double *current_ramp_tcp,
                              double *out_of_camera_j_low,
                              double *above_arena_j, double *above_arena_tcp,
                              f32 robot_speed, f32 robot_acc) {

    // grab ramp from old location
    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p2 = {pick_tcp,    PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p3 = {pick_tcp2,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop) {
        gripper->close_async(control_state);
    }

    // put ramp in new location
    double pick_tcp_path_zero_orien[6];
    pick_tcp_path_zero_orien[0] = pick_tcp2[0];
    pick_tcp_path_zero_orien[1] = pick_tcp2[1];
    pick_tcp_path_zero_orien[2] = pick_tcp2[2] + 0.08;
    pick_tcp_path_zero_orien[3] = 0;
    pick_tcp_path_zero_orien[4] = -3.1415415898433214;
    pick_tcp_path_zero_orien[5] = 0;

    // new location
    double place_tcp2[6];
    tcp_from(robot_control, place_tcp2, pick_tcp_path_zero_orien,
             robot_tcp->pos, robot_tcp->rz);
    memcpy(current_ramp_tcp, place_tcp2, 6 * sizeof(double));

    double place_tcp[6];
    memcpy(place_tcp, place_tcp2, 6 * sizeof(double));
    place_tcp[2] = pick_tcp_path_zero_orien[2];

    PathPoint p4 = {pick_tcp_path_zero_orien,
                    PathEntry::MoveL,
                    PathEntry::PositionTcpPose,
                    robot_speed,
                    robot_acc,
                    0};
    PathPoint p5 = {place_tcp,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p6 = {place_tcp2,  PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path1);
    }

    if (!control_state->stop) {
        gripper->open_async(control_state);
    }

    // get out of the way
    PathPoint p7 = {place_tcp,   PathEntry::MoveL, PathEntry::PositionTcpPose,
                    robot_speed, robot_acc,        0};
    PathPoint p8 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints,
                    robot_speed,   robot_acc,        0};
    PathPoint p9 = {
        out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints,
        robot_speed,         robot_acc,        0};

    std::vector<PathPoint> path2_pts = {p7, p8, p9};
    Path path2 = create_a_path(path2_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path2);
    }
}

void get_pose(RTDEReceiveInterface *robot_receive, mat3 rotation_matrix,
              vec3 tvec) {
    std::vector<double> actual_tcp_pose = robot_receive->getActualTCPPose();
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    std::cout << "actual_tcp_pose: " << std::endl;
    for (int i = 0; i < actual_tcp_pose.size(); i++)
        std::cout << actual_tcp_pose.at(i) << ",";
    std::cout << std::endl;

    std::cout << "actual_joint_q: " << std::endl;
    for (int i = 0; i < actual_joint_q.size(); i++)
        std::cout << actual_joint_q.at(i) << ", ";
    std::cout << std::endl;

    vec3 tcp_pos = {(float)actual_tcp_pose[0] * 1000.0f,
                    (float)actual_tcp_pose[1] * 1000.0f,
                    (float)actual_tcp_pose[2] * 1000.0f};
    vec3 rig_tcp_pos =
        inverse_coordinate_transfer(rotation_matrix, tvec, tcp_pos);
    printf("rig space: ");
    print_vec(rig_tcp_pos);
    printf("\n");

    vec3 mujoco_tcp_pos =
        coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, rig_tcp_pos);
    printf("mujoco space: ");
    print_vec(mujoco_tcp_pos);
    printf("\n");
}

#endif
