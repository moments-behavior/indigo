#include "robot_control.h"

void print_status(int status) {
    switch (status) {
    case RobotiqGripper::MOVING:
        std::cout << "moving";
        break;
    case RobotiqGripper::STOPPED_OUTER_OBJECT:
        std::cout << "outer object detected";
        break;
    case RobotiqGripper::STOPPED_INNER_OBJECT:
        std::cout << "inner object detected";
        break;
    case RobotiqGripper::AT_DEST:
        std::cout << "at destination";
        break;
    }
    std::cout << std::endl;
}

void moveJ_async(RTDEControlInterface *grimlock_control,
                 ControlState *control_state, std::vector<double> &joint_psn,
                 double speed, double acceleration) {

    // std::cout << "before start: " <<
    // grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveJ(joint_psn, speed, acceleration, true);

    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0) {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } else {
            grimlock_control->stopJ(1.0);
            // std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << grimlock_control->getAsyncOperationProgress()
              << std::endl;
}

void moveL_async(RTDEControlInterface *grimlock_control,
                 ControlState *control_state, std::vector<double> &tcp,
                 double speed, double acceleration) {

    // std::cout << "before start: " <<
    // grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveL(tcp, speed, acceleration, true);

    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0) {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } else {
            grimlock_control->stopL(1.0);
            // std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    // std::cout << "end: " << grimlock_control->getAsyncOperationProgress() <<
    // std::endl;
}

void moveJ_path_async(RTDEControlInterface *grimlock_control,
                      ControlState *control_state,
                      std::vector<std::vector<double>> &path) {

    // std::cout << "before start: " <<
    // grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveJ(path, true);

    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0) {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } else {
            grimlock_control->stopJ(1.0);
            // std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    // std::cout << "end: " << grimlock_control->getAsyncOperationProgress() <<
    // std::endl;
}

// void move_path_async(RTDEControlInterface *grimlock_control,
//                      ControlState *control_state, ur_rtde::Path &path) {
//     // std::cout << "Move path asynchronously with progress feedback..." <<
//     // std::endl; std::cout << "before start: " <<
//     // grimlock_control->getAsyncOperationProgress() << std::endl;
//     grimlock_control->movePath(path, true);
//     // std::cout << "after start: " <<
//     // grimlock_control->getAsyncOperationProgress() << std::endl; Wait for
//     // start of asynchronous operation
//     while (grimlock_control->getAsyncOperationProgress() < 0) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(10));
//     }
//     // std::cout << "Async path started.. " << std::endl;
//     // Wait for end of asynchronous operation
//     int waypoint = -1;
//     // std::cout << "at beginning: " <<
//     // grimlock_control->getAsyncOperationProgress() << std::endl;
//     while (grimlock_control->getAsyncOperationProgress() >= 0) {
//         if (!control_state->stop) {
//             std::this_thread::sleep_for(std::chrono::milliseconds(20));
//             int new_waypoint = grimlock_control->getAsyncOperationProgress();
//             if (new_waypoint != waypoint) {
//                 waypoint = new_waypoint;
//                 // std::cout << "Moving to path waypoint " << waypoint <<
//                 // std::endl;
//             }
//         } else {
//             grimlock_control->stopJ(1.0);
//             // std::cout << "Async path interrupted" << std::endl;
//             return;
//         }
//     }
//     // std::cout << "Async path finished...\n\n" << std::endl;
// }

void move_path_async(ur_rtde::RTDEControlInterface *ctrl, ControlState *st,
                     ur_rtde::Path &path) {
    // Start async motion
    ctrl->movePath(path, true);

    // Wait for async start
    while (true) {
        if (st->stop) {
            ctrl->stopJ(1.0);
            return;
        }

        int p = ctrl->getAsyncOperationProgress();
        if (p >= 0)
            break;

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Wait for async end
    int waypoint = -1;
    while (true) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        if (st->stop) {
            ctrl->stopJ(1.0);
            return;
        }

        int p = ctrl->getAsyncOperationProgress(); // single call per iteration
        if (p < 0)
            break;

        if (p != waypoint) {
            waypoint = p;
            // optional logging
        }
    }

    // Small settle delay to avoid issuing commands at the exact finish edge
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
}

// void gripper_close_async(RobotiqGripper *gripper, ControlState
// *control_state) {
//     // gripper close
//     gripper->close();
//     while (gripper->objectDetectionStatus() == RobotiqGripper::MOVING) {
//         if (!control_state->stop) {
//             // std::cout << "waiting..." << std::endl;
//             std::this_thread::sleep_for(std::chrono::milliseconds(100));
//         } else {
//             // std::cout << "Gripper interrupted" << std::endl;
//             return;
//         }
//     }
//     print_status(gripper->objectDetectionStatus());
// }

void gripper_close_async(RobotiqGripper *gripper, ControlState *control_state) {
    gripper->close();

    while (true) {
        if (control_state->stop)
            return;

        auto status = gripper->objectDetectionStatus();
        if (status != RobotiqGripper::MOVING) {
            print_status(status);
            return;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void gripper_open_sync(RobotiqGripper *gripper, ControlState *control_state,
                       int open_mm) {
    gripper->move(open_mm);
    int status = gripper->waitForMotionComplete();
    print_status(status);
}

// void gripper_open_async(RobotiqGripper *gripper, ControlState *control_state)
// {
//     // gripper close
//     gripper->open();
//     while (gripper->objectDetectionStatus() == RobotiqGripper::MOVING) {
//         if (!control_state->stop) {
//             // std::cout << "waiting..." << std::endl;
//             std::this_thread::sleep_for(std::chrono::milliseconds(100));
//         } else {
//             // std::cout << "Gripper interrupted" << std::endl;
//             return;
//         }
//     }
//     print_status(gripper->objectDetectionStatus());
// }

void gripper_open_async(RobotiqGripper *gripper, ControlState *control_state) {
    gripper->open();

    while (true) {
        if (control_state->stop)
            return;

        auto status = gripper->objectDetectionStatus();
        if (status != RobotiqGripper::MOVING) {
            print_status(status);
            return;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

std::vector<double> make_path_entry(std::vector<double> &entry_tcp,
                                    f32 velocity, f32 acceleration, f32 blend) {
    std::vector<double> path_entry(entry_tcp.begin(), entry_tcp.end());
    path_entry.push_back(velocity);
    path_entry.push_back(acceleration);
    path_entry.push_back(blend);
    return path_entry;
}

std::vector<double> make_path_entry(double *entry_tcp, f32 velocity,
                                    f32 acceleration, f32 blend) {
    std::vector<double> path_entry;
    for (int i = 0; i < 6; i++) {
        path_entry.push_back(entry_tcp[i]);
    }

    path_entry.push_back(velocity);
    path_entry.push_back(acceleration);
    path_entry.push_back(blend);
    return path_entry;
}

Path create_a_path(std::vector<PathPoint> path_pts) {
    Path path;
    for (int i = 0; i < path_pts.size(); i++) {
        std::vector<double> path_entry =
            make_path_entry(path_pts[i].pos, path_pts[i].vel, path_pts[i].acc,
                            path_pts[i].blend);
        path.addEntry({path_pts[i].mov_type, path_pts[i].pos_type, path_entry});
    }
    return path;
}
