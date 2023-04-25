#ifndef GRIMLOCK
#define GRIMLOCK
#include "utility.h"
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/robotiq_gripper.h>

using namespace ur_rtde;

struct ControlState {
    bool exit;
    int ball_idx;
    bool simple_task;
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
    GoHome, GoWorksurface, OpenGripper, CloseGripper, StopJ, StopL, GrabBall
};
 
constexpr const char* ActionPrimitivesToString(ActionPrimitives e) noexcept
{
    switch (e)
    {
        case ActionPrimitives::GoHome: return "GoHome";
        case ActionPrimitives::GoWorksurface: return "GoWorksurface";
        case ActionPrimitives::OpenGripper: return "OpenGripper";
        case ActionPrimitives::CloseGripper: return "CloseGripper";
        case ActionPrimitives::StopJ: return "StopJ";
        case ActionPrimitives::StopL: return "StopL";
        case ActionPrimitives::GrabBall: return "GrabBall";
    }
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

    while (!control_state->exit) {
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
            } else if (action == StopJ) {
                grimlock_control.stopJ(1.0);
            } else if (action == StopL) {
                grimlock_control.stopL(1.0);
            } else if (action == GrabBall) {
                ur_rtde::Path path;
                ur_rtde::Path path_reverse;
                double velocity = 1.3;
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


                std::cout << "Move path asynchronously with progress feedback..." << std::endl;
                grimlock_control.movePath(path, true);

                // Wait for start of asynchronous operation
                while (grimlock_control.getAsyncOperationProgress() <= 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                std::cout << "Async path started.. " << std::endl;
                // Wait for end of asynchronous operation
                int waypoint = -1;
                std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                while (grimlock_control.getAsyncOperationProgress() >= 1)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    int new_waypoint = grimlock_control.getAsyncOperationProgress();
                    if (new_waypoint != waypoint)
                    {
                        waypoint = new_waypoint;
                        std::cout << "Moving to path waypoint " << waypoint << std::endl;
                    }
                }
                std::cout << "Async path finished...\n\n"
                          << std::endl;

                // gripper close
                gripper.close();
                while (RobotiqGripper::MOVING == gripper.objectDetectionStatus())
                {
                    std::cout << "waiting..." << std::endl;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                printStatus(gripper.objectDetectionStatus());
            
                // if (RobotiqGripper::STOPPED_INNER_OBJECT == gripper.objectDetectionStatus()) 
                {
                    control_state->ball_idx = control_state->ball_idx + 1;
                    std::cout << "ball idx: " << control_state->ball_idx << std::endl;
                    // get ball, reverse the trajectories  
                    path_reverse.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, ball_prepare_t});
                    path_reverse.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {-1.0922616163836878, -1.812662740746969, 1.0695455710040491, -0.826763467197754, -1.5725553671466272, 0.48458147048950195, velocity, acceleration, 0}});
                    path_reverse.addEntry({PathEntry::MoveJ,
                               PathEntry::PositionJoints,
                               {0.24034643173217773, -1.8223873577513636, 1.5712783972369593, -2.9112163982787074, -1.8073275724994105, -1.475520435963766, velocity, acceleration, 0}}); 
                    grimlock_control.movePath(path_reverse, true);

                    // Wait for start of asynchronous operation
                    while (grimlock_control.getAsyncOperationProgress() <= 0)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    }
                    std::cout << "Async path started.. " << std::endl;
                    // Wait for end of asynchronous operation
                    int waypoint = -1;
                    std::cout << "at beginning: " << grimlock_control.getAsyncOperationProgress() << std::endl;
                    while (grimlock_control.getAsyncOperationProgress() >= 1)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        int new_waypoint = grimlock_control.getAsyncOperationProgress();
                        if (new_waypoint != waypoint)
                        {
                            waypoint = new_waypoint;
                            std::cout << "Moving to path waypoint " << waypoint << std::endl;
                        }
                    }
                    std::cout << "Async path finished...\n\n"
                            << std::endl;
                }

            }
        }
    }
    
    printf("Robot thread exit\n");
}

#endif
