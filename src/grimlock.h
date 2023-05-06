#ifndef GRIMLOCK
#define GRIMLOCK
#include "utility.h"
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/robotiq_gripper.h>
#include <iostream>
#include <string>

using namespace ur_rtde;
using namespace std::chrono;

struct ControlState {
    bool activate = false;
    int ball_idx = 0;
    bool simple_task = true;
    bool stop = false;
    bool jogging = false;
};

void printStatus(int Status) {
    switch (Status)
    {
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

enum ActionPrimitives {   
    GoHome, GoWorksurface, OpenGripper, CloseGripper, StopJ, StopL, GrabBall, PlaceBallRamp, DropBall, InitiateJogging, JogUp, StopJogging, GetPose
};

static const char *ActionPrimitivesStr[] = {"GoHome", "GoWorksurface", "OpenGripper", "CloseGripper", "StopJ", "StopL", "GrabBall", "PlaceBallRamp", "DropBall", "InitiateJogging", "JogUp", "StopJogging", "GetPose"};

void move_path_async(RTDEControlInterface* grimlock_control, ControlState* control_state, ur_rtde::Path& path)
{
    std::cout << "Move path asynchronously with progress feedback..." << std::endl;
    grimlock_control->movePath(path, true);

    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() <= 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async path started.. " << std::endl;
    // Wait for end of asynchronous operation
    int waypoint = -1;
    std::cout << "at beginning: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    while (grimlock_control->getAsyncOperationProgress() >= 1)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            int new_waypoint = grimlock_control->getAsyncOperationProgress();
            if (new_waypoint != waypoint)
            {
                waypoint = new_waypoint;
                std::cout << "Moving to path waypoint " << waypoint << std::endl;
            }
        } else {
            grimlock_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "Async path finished...\n\n" << std::endl;
}

void gripper_close_async(RobotiqGripper* gripper, ControlState* control_state)
{
    // gripper close
    gripper->close();
    while (gripper->objectDetectionStatus() == RobotiqGripper::MOVING)
    {
        if (!control_state->stop) {
            std::cout << "waiting..." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else {
            std::cout << "Gripper interrupted" << std::endl;
            return;
        }
    }
    printStatus(gripper->objectDetectionStatus());
}

void gripper_open_sync(RobotiqGripper* gripper, ControlState* control_state, int open_mm)
{
    gripper->move(open_mm);
    int status = gripper->waitForMotionComplete();
    printStatus(status);
}

void robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue) {
    
    RTDEControlInterface grimlock_control(ip);
    RTDEReceiveInterface grimlock_receive(ip);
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
    gripper.setSpeed(0.5);
    gripper.move(70);

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()){
            int action = queue->pop();
            if (action == GoHome) {
                std::vector<double> home_j = {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766};
                grimlock_control.moveJ(home_j, 0.8, 0.6, true);  
            } else if (action == GoWorksurface) {
                std::vector<double> work_surface_j = {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195};
                grimlock_control.moveJ(work_surface_j, 1.0, 1.5, true);
            } else if (action == OpenGripper) {
                gripper.move(70);
            } else if (action == CloseGripper) {
                gripper.close();
            } else if (action == InitiateJogging) {
                double speed_magnitude = 0.15;
                std::vector<double> speed_vector = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                grimlock_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);
            } else if (action == StopJogging) {
                grimlock_control.jogStop();
            } else if (action == JogUp) {
                steady_clock::time_point t_start = grimlock_control.initPeriod();
                double speed_magnitude = 0.15;
                std::vector<double> speed_vector = {0.0, 0.0, -speed_magnitude, 0.0, 0.0, 0.0};
                grimlock_control.jogStart(speed_vector, RTDEControlInterface::FEATURE_TOOL);
                grimlock_control.waitPeriod(t_start);
            } else if (action == StopJ) {
                grimlock_control.stopJ(1.0);
            } else if (action == StopL) {
                grimlock_control.stopL(1.0);
            } else if (action == GetPose) {
                std::vector<double> actual_tcp_pose = grimlock_receive.getActualTCPPose();
                std::vector<double> actual_joint_q = grimlock_receive.getActualQ();
                std::cout << "actual_tcp_pose: " << std::endl;
                for(int i=0; i < actual_tcp_pose.size(); i++)
                    std::cout << actual_tcp_pose.at(i) << ' ';
                std::cout << std::endl;


                std::cout << "actual_joint_q: " << std::endl;
                for(int i=0; i < actual_joint_q.size(); i++)
                    std::cout << actual_joint_q.at(i) << ' ';
                std::cout << std::endl;
                
            } else if (action == GrabBall) {
                ur_rtde::Path path;
                ur_rtde::Path path_reverse;
                double velocity = 2;
                double acceleration = 1.3;
                std::vector<double> first_ball_t = {-0.33578495717368995, 0.269444664482073, 0.9820136025051056, 3.141554034724478, -0.009170211620387286, 6.435904060177224e-05};
                int ball_row = control_state->ball_idx / 4;
                int ball_col =  control_state->ball_idx % 4; 
                std::vector<double> grab_ball_t = first_ball_t;
                grab_ball_t[0] += 0.066 * float(ball_row);
                grab_ball_t[1] += 0.066 * float(ball_col);
                std::vector<double> ball_z_up = grab_ball_t;
                ball_z_up[2] += 0.05;
                std::vector<double> ball_prepare_t;
                for (int i = 0; i < ball_z_up.size(); i++)
                    ball_prepare_t.push_back(ball_z_up[i]);
                ball_prepare_t.push_back(velocity);
                ball_prepare_t.push_back(acceleration);
                ball_prepare_t.push_back(0);

                std::vector<double> ball_t = ball_prepare_t;
                ball_t[2] -= 0.05;

                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}}); // move to initial position using movej with inverse kinematics
                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195, velocity, acceleration, 0}});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_prepare_t});
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_t});

            
                // get ball, reverse the trajectories  
                path_reverse.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_prepare_t});
                path_reverse.addEntry({PathEntry::MoveJ,
                            PathEntry::PositionJoints,
                            {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195, velocity, acceleration, 0}});
                path_reverse.addEntry({PathEntry::MoveJ,
                            PathEntry::PositionJoints,
                            {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}}); 

                if (!control_state->stop) {
                    move_path_async(&grimlock_control, control_state, path);
                }

                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }
                
                if (!control_state->stop) {
                    move_path_async(&grimlock_control, control_state, path_reverse);
                }
                
                if (RobotiqGripper::STOPPED_INNER_OBJECT == gripper.objectDetectionStatus()) {
                    control_state->ball_idx = control_state->ball_idx + 1;
                }
            } else if (action == PlaceBallRamp) {
                std::vector<double> drop_ball_t; 
                // make the path, functionalize it 
                if (control_state->simple_task) {
                    drop_ball_t = {-0.5148749125401396, -0.5874186224841548, 0.3507017711584146, -1.201906495998176, 2.729668816002247, -0.4719344430225414};
                } else {
                    drop_ball_t = {-0.6039449461091941, -0.500736383332437, 0.3826673078527866, -1.2019741590191333, 2.729674424396362, -0.4719312874370168};
                }
                
                std::vector<double> above_ramp_t = drop_ball_t;
                above_ramp_t[2] = drop_ball_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.3;
                double acceleration = 1.3;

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
                    move_path_async(&grimlock_control, control_state, path);
                }
            }  else if (action == DropBall) {
                
                std::vector<double> above_ramp_t = grimlock_receive.getActualTCPPose();
                above_ramp_t[2] = above_ramp_t[2] + 0.15;

                ur_rtde::Path path;
                double velocity = 1.3;
                double acceleration = 1.3;

                std::vector<double> above_ramp_t_path;

                for (int i = 0; i < above_ramp_t.size(); i++)
                    above_ramp_t_path.push_back(above_ramp_t[i]);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0.5);
                above_ramp_t_path.push_back(0);
                                
                path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                path.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}});
                               
                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 70);
                }

                if (!control_state->stop) {
                    move_path_async(&grimlock_control, control_state, path);
                }

            }
        }
    }
    
    grimlock_control.stopScript();
    printf("Robot thread exit\n");
}

#endif
