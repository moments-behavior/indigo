#include "robot_thread.h"

void robot_power_on(RobotRig *robot_rig, int robot_idx) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    std::cout << decode_robot_status(robot_receive.getRobotStatus())
              << std::endl;

    RobotStatus robot_status =
        decode_robot_status(robot_receive.getRobotStatus());
    DashboardClient dash(work_ip);
    if (robot_status.power_on) {
        std::cout << "Robot already powered on." << std::endl;
    } else {
        dash.connect();
        dash.powerOn();
        for (int i = 0; i < 50; ++i) { // ~5s timeout
            std::this_thread::sleep_for(100ms);
            if (dash.robotmode() == "IDLE")
                break;
        }
        dash.brakeRelease();           // releases brakes
        for (int i = 0; i < 50; ++i) { // ~5s timeout
            std::this_thread::sleep_for(100ms);
            if (dash.robotmode() == "IDLE")
                break;
        }
    }
}

void robot_power_off(RobotRig *robot_rig, int robot_idx) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    std::cout << decode_robot_status(robot_receive.getRobotStatus())
              << std::endl;

    RobotStatus robot_status =
        decode_robot_status(robot_receive.getRobotStatus());
    DashboardClient dash(work_ip);
    if (robot_status.power_on) {
        dash.connect();
        dash.powerOff();
    }
}

static bool is_motion_cmd(Cmd c) {
    return (c == Cmd::UP || c == Cmd::DOWN || c == Cmd::LEFT ||
            c == Cmd::RIGHT);
}

static std::vector<double> make_motion_vector(Cmd c, double s) {
    switch (c) {
    case Cmd::UP:
        return {0.0, 0.0, -s, 0.0, 0.0, 0.0};
    case Cmd::DOWN:
        return {0.0, 0.0, s, 0.0, 0.0, 0.0};
    case Cmd::LEFT:
        return {s, 0.0, 0.0, 0.0, 0.0, 0.0};
    case Cmd::RIGHT:
        return {-s, 0.0, 0.0, 0.0, 0.0, 0.0};
    default:
        return std::vector<double>(6, 0.0);
    }
}

void robot_jog(RobotRig *robot_rig, int robot_idx, double *joint_position,
               double *gripper_velocity) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip =
        robot->control_state.offline_mode ? robot->offline_ip : robot->ip;

    RTDEReceiveInterface robot_receive(work_ip);
    DashboardClient dash(work_ip);
    dash.connect();

    if (robot_receive.isProtectiveStopped()) {
        std::cout << "Clearing protective stop…: " << robot_idx << std::endl;
        dash.closeSafetyPopup();
        dash.closePopup();
        dash.unlockProtectiveStop();
    }

    RTDEControlInterface robot_control(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6],
                         gripper_velocity, robot->control_state.offline_mode,
                         false);

    std::thread virtual_robot_thread(&sync_virtual_robot_thread, &robot_receive,
                                     &gripper, joint_position, robot);

    std::vector<double> speed_vector(6, 0.0);
    robot_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);

    Cmd last_motion_cmd = Cmd::IDLE;

    while (robot->control_state.activate) {
        auto t_start = robot_control.initPeriod();

        if (g_selected_robot.load(std::memory_order_acquire) == robot_idx) {
            Cmd cmd = g_cmd.load(std::memory_order_acquire);
            double speed_magnitude =
                g_speed_mag.load(std::memory_order_acquire);

            if (is_motion_cmd(cmd)) {
                if (cmd != last_motion_cmd) {
                    speed_vector = make_motion_vector(cmd, speed_magnitude);
                    robot_control.jogStart(speed_vector,
                                           RTDEControlInterface::FEATURE_TOOL);
                    last_motion_cmd = cmd;
                }
            } else {
                // Stop motion if active
                if (last_motion_cmd != Cmd::IDLE) {
                    speed_vector.assign(6, 0.0);
                    robot_control.jogStart(speed_vector,
                                           RTDEControlInterface::FEATURE_TOOL);
                    last_motion_cmd = Cmd::IDLE;
                }

                // Edge-triggered gripper actions
                switch (cmd) {
                case Cmd::GRIPPER_ACTIVATE:
                    gripper.active();
                    g_cmd.store(Cmd::IDLE, std::memory_order_release);
                    break;
                case Cmd::GRIPPER_OPEN:
                    gripper.open_async(&robot->control_state);
                    g_cmd.store(Cmd::IDLE, std::memory_order_release);
                    break;
                case Cmd::GRIPPER_CLOSE:
                    gripper.close_async(&robot->control_state);
                    g_cmd.store(Cmd::IDLE, std::memory_order_release);
                    break;
                default:
                    break; // IDLE or unknown
                }
            }
        }

        robot_control.waitPeriod(t_start);
    }

    robot_control.jogStop();
    robot_control.stopScript();

    if (virtual_robot_thread.joinable())
        virtual_robot_thread.join();
}

void robot_work(RobotRig *robot_rig, int robot_idx, double *joint_position,
                double *gripper_velocity) {
    RobotData *robot = &robot_rig->robots[robot_idx];

    std::string work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }
    RTDEReceiveInterface robot_receive(work_ip);
    RTDEControlInterface robot_control(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6],
                         gripper_velocity, robot->control_state.offline_mode,
                         true);
    std::thread virtual_robot_thread =
        std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper,
                    joint_position, robot);

    std::vector<double> speed_vector = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    // steady_clock::time_point t_start;

    while (robot->control_state.activate) {
        // std::this_thread::sleep_for(std::chrono::milliseconds(200));
        while (!robot->queue->empty()) {
            {
                const std::lock_guard<std::mutex> lock(
                    g_robot_mutex[robot_idx]);
                g_robot_state[robot_idx] = RobotBusy;
            }
            ThreadMessage message = robot->queue->pop();
            // t_start = robot_control.initPeriod();

            switch (message.action) {
            case StartTeachMode: {
                if (robot_control.teachMode()) {
                    robot->control_state.mode = TeachMode;
                }
                break;
            }
            case EndTeachMode: {
                if (robot_control.endTeachMode()) {
                    robot->control_state.mode = RemoteMode;
                }
                break;
            }
            case OpenGripper: {
                gripper.move(140);
                break;
            }
            case CloseGripper: {
                gripper.close();
                break;
            }
            case StopJ: {
                robot_control.stopJ(1.0);
                break;
            }
            case GoAboveArena:
                go_above_arena(&robot_control, &robot_receive,
                               &robot->control_state, above_arena_j[robot_idx],
                               robot_speed, robot_acc);
                break;
            case GoHome: {
                go_home(&robot_control, &robot_receive, &robot->control_state,
                        out_of_camera_low_j[robot_idx], 0.5, 0.5);
                break;
            }
            case EmptyContainer: {
                pick_up_object(&robot_control, &gripper, &robot->control_state,
                               above_arena_j[robot_idx],
                               message.object->current_robot_tcp, robot_speed,
                               robot_acc, message.object->gripper_grab_width);
                empty_container(&robot_control, &gripper, &robot->control_state,
                                message.object->current_robot_tcp,
                                above_arena_j[robot_idx],
                                empty_container_0_j[robot_idx],
                                empty_container_1_tcp[robot_idx], robot_speed,
                                robot_acc, message.object->gripper_grab_width);
                break;
            }
            case GrabBall: {
                if (robot_rig->dispenser_close[robot_idx]) {
                    grab_ball(&robot_control, &gripper, &robot->control_state,
                              out_of_camera_low_j[robot_idx],
                              ball_to_dispenser_tcp, ball_tcp_close[robot_idx],
                              above_arena_j[robot_idx], 1.0, 1.0);
                } else {
                    grab_ball(&robot_control, &gripper, &robot->control_state,
                              out_of_camera_low_j[robot_idx],
                              ball_to_dispenser_tcp, ball_tcp_far[robot_idx],
                              above_arena_j[robot_idx], 1.0, 1.0);
                }
                if (robot_rig->decrese_ball_counter[robot_idx] == 1) {
                    robot_rig->dispenser_close[robot_idx] =
                        !robot_rig->dispenser_close[robot_idx];
                    robot_rig->decrese_ball_counter[robot_idx] =
                        robot_rig->max_number_of_dispense_balls;
                } else {
                    robot_rig->decrese_ball_counter[robot_idx]--;
                }
                break;
            }
            case GrabBallCalib: {
                grab_ball(&robot_control, &gripper, &robot->control_state,
                          out_of_camera_low_j[robot_idx], ball_to_dispenser_tcp,
                          ball_tcp_close[robot_idx], above_arena_j[robot_idx],
                          1.0, 1.0);
                calib_state = CalibWaitNext;
                break;
            }
            case BallMovement: {
                ball_movement(&robot_control, &gripper, &robot->control_state,
                              ball_calibration, 9, 0.5, 0.5);
                break;
            }
            case CameraCalibration: {
                grab_jet_board(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx], grab_jet_board_j[robot_idx],
                    remove_jet_board_j[robot_idx], jet_board_clean_j[robot_idx],
                    jet_board_init_j[robot_idx], 0.8, 0.8);
                if (robot_idx == 0) {
                    board_movement(&robot_control, &gripper,
                                   &robot->control_state,
                                   bumblebee_calibration_tcp, 42, 0.4, 0.4);
                } else if (robot_idx == 2) {
                    board_movement(&robot_control, &gripper,
                                   &robot->control_state,
                                   grimlock_calibration_tcp, 34, 0.4, 0.4);
                }
                put_jet_board_back(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx], grab_jet_board_j[robot_idx],
                    remove_jet_board_j[robot_idx], jet_board_clean_j[robot_idx],
                    jet_board_init_j[robot_idx], 0.8, 0.8);
                break;
            }
            case GiveBall: {
                give_ball(&robot_control, &gripper, &robot->control_state,
                          &message.object->robot_tcp,
                          message.object->current_robot_tcp,
                          above_arena_tcp[robot_idx], robot_speed, robot_acc);
                break;
            }
            case DropBall: {
                drop_ball(
                    &robot_control, &gripper, &robot->control_state,
                    message.object->current_robot_tcp, above_arena_j[robot_idx],
                    out_of_camera_low_j[robot_idx], robot_speed, robot_acc);
                break;
            }
            case GrabObjectFloor: {
                grab_object_floor(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx],
                    message.object->initial_robot_tcp, above_arena_j[robot_idx],
                    robot_speed, robot_acc, message.object->gripper_grab_width);
                break;
            }
            case PutObjectFloor: {
                pick_up_object(&robot_control, &gripper, &robot->control_state,
                               above_arena_j[robot_idx],
                               message.object->current_robot_tcp, robot_speed,
                               robot_acc, message.object->gripper_grab_width);
                put_object_floor(
                    &robot_control, &gripper, &robot->control_state,
                    out_of_camera_low_j[robot_idx],
                    message.object->initial_robot_tcp, above_arena_j[robot_idx],
                    robot_speed, robot_acc, message.object->gripper_grab_width);
                message.object->t_state.state = OFFARENA;
                break;
            }
            case PlaceObjectAt: {
                place_object_at(&robot_control, &gripper, &robot->control_state,
                                &message.object->robot_tcp,
                                message.object->current_robot_tcp,
                                out_of_camera_low_j[robot_idx],
                                above_arena_j[robot_idx],
                                above_arena_tcp[robot_idx], robot_speed,
                                robot_acc, message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case PlaceObjectAtThenHome: {
                place_object_at_then_home(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    above_arena_tcp[robot_idx], robot_speed, robot_acc,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case PlaceBallOn: {
                place_ball_on(&robot_control, &gripper, &robot->control_state,
                              &message.object->robot_tcp,
                              message.object->current_robot_tcp,
                              above_arena_tcp[robot_idx], robot_speed,
                              robot_acc);
                break;
            }
            case ReplaceObject: {
                replace_object(&robot_control, &gripper, &robot->control_state,
                               &message.object->robot_tcp,
                               message.object->current_robot_tcp,
                               out_of_camera_low_j[robot_idx],
                               above_arena_j[robot_idx],
                               above_arena_tcp[robot_idx], robot_speed,
                               robot_acc, message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case ReplaceObjectThenHome: {
                replace_object_then_home(
                    &robot_control, &gripper, &robot->control_state,
                    &message.object->robot_tcp,
                    message.object->current_robot_tcp,
                    out_of_camera_low_j[robot_idx], above_arena_j[robot_idx],
                    above_arena_tcp[robot_idx], robot_speed, robot_acc,
                    message.object->gripper_grab_width);
                message.object->t_state.state = ONARENA;
                break;
            }
            case UpdateObjectTcp: {
                tcp_from(&robot_control, message.object->current_robot_tcp,
                         above_arena_tcp[robot_idx],
                         &message.object->robot_tcp.pos,
                         &message.object->robot_tcp.rz);
                break;
            }
            case GetPose: {
                get_pose(&robot_receive, robot->rotation_matrix, robot->tvec);
                break;
            }
            }
        }

        {
            const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
            g_robot_state[robot_idx] = RobotIdle;
        }
    }
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}
