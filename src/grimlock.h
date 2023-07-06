#ifndef ROBOTCONTROLLER
#define ROBOTCONTROLLER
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
    int robot_state = 0;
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
    GoHome, GiveBall, PlaceRampArena, GrabRampShelf, GoHomeLeft, GoAboveArena, PlaceBallArena, GoWorksurface, OpenGripper, CloseGripper, StopJ, StopL, GrabBall, PlaceBallRamp, DropBall, InitiateJogging, JogUp, StopJogging, GetPose, PoseTrans, ObstacleMoveRight, ObstacleMoveLeft, ObstacleMoveForward, ObstacleMoveBack, InitialObstacleLocation, EndOfIdentification, MoveRampLeft, MoveRampRight, PlaceBallRampRight, PlaceBallRampLeft
};

static const char *ActionPrimitivesStr[] = {"GoHome", "GiveBall", "PlaceRampArena", "GrabRampShelf", "GoHomeLeft", "GoAboveArena", "PlaceBallArena", "GoWorksurface", "OpenGripper", "CloseGripper", "StopJ", "StopL", "GrabBall", "PlaceBallRamp", "DropBall", "InitiateJogging", "JogUp", "StopJogging", "GetPose", "PoseTrans", "ObstacleMoveRight", "ObstacleMoveLeft", "ObstacleMoveForward", "ObstacleMoveBack", "InitialObstacleLocation", "EndOfIdentification", "MoveRampLeft", "MoveRampRight", "PlaceBallRampRight", "PlaceBallRampLeft"};

void moveJ_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<double>& joint_psn, double speed, double acceleration)
{

    std::cout << "before start: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveJ(joint_psn, speed, acceleration, true);  


    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            grimlock_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << grimlock_control->getAsyncOperationProgress() << std::endl;
}

void moveL_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<double>& tcp, double speed, double acceleration)
{

    std::cout << "before start: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveL(tcp, speed, acceleration, true);  


    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            grimlock_control->stopL(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << grimlock_control->getAsyncOperationProgress() << std::endl;
}


void moveJ_path_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<std::vector<double>>& path)
{

    std::cout << "before start: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->moveJ(path, true);  


    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (grimlock_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            grimlock_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << grimlock_control->getAsyncOperationProgress() << std::endl;
}

void move_path_async(RTDEControlInterface* grimlock_control, ControlState* control_state, ur_rtde::Path& path)
{
    std::cout << "Move path asynchronously with progress feedback..." << std::endl;
    std::cout << "before start: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    grimlock_control->movePath(path, true);
    std::cout << "after start: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    // Wait for start of asynchronous operation
    while (grimlock_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async path started.. " << std::endl;
    // Wait for end of asynchronous operation
    int waypoint = -1;
    std::cout << "at beginning: " << grimlock_control->getAsyncOperationProgress() << std::endl;
    while (grimlock_control->getAsyncOperationProgress() >= 0)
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

void move_arena_obstacle(RTDEControlInterface* robot_control, RobotiqGripper* gripper, ControlState* control_state, std::vector<double>& above_arena_j, std::vector<double>& obstacle_state_0, std::vector<double>& obstacle_state_1, std::vector<double>& out_of_camera_j) 
{
    // obstacle_state_0 is from 
    // move to ball location 

    if (!control_state->stop) {
        moveJ_async(robot_control, control_state, above_arena_j, 1.2, 1.0);
    }

    // move above the obstacle    
    std::vector<double> above_obstacle = obstacle_state_0;
    above_obstacle[2] = above_obstacle[2] + 0.10;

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
    above_obstacle_path.push_back(0.8);
    above_obstacle_path.push_back(0.8);
    above_obstacle_path.push_back(0);

    path.addEntry({PathEntry::MoveJ, PathEntry::PositionTcpPose, above_obstacle_path});
    path.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, obstacle_state_0_path});

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path);
    }

    if (!control_state->stop) {
        gripper_close_async(gripper, control_state);
    }

    // go up and then go right and then go down 
    ur_rtde::Path path2;
    
    if (!control_state->stop) {
        moveL_async(robot_control, control_state, above_obstacle, 0.5, 0.5); }

    std::vector<double> above_obstacle_1 = obstacle_state_1;
    std::vector<double> place_obstacle_1 = obstacle_state_1;
    place_obstacle_1[2] = place_obstacle_1[2] + 0.002;
    above_obstacle_1[2] = above_obstacle_1[2] + 0.10;

    std::vector<double> obstacle_state_1_path;
    std::vector<double> above_obstacle_1_path;
    std::vector<double> place_obstacle_1_path;

    for (int i = 0; i < obstacle_state_1.size(); i++)
        obstacle_state_1_path.push_back(obstacle_state_1[i]);
    obstacle_state_1_path.push_back(velocity);
    obstacle_state_1_path.push_back(acceleration);
    obstacle_state_1_path.push_back(0);

    for (int i = 0; i < above_obstacle_1.size(); i++)
        above_obstacle_1_path.push_back(above_obstacle_1[i]);
    above_obstacle_1_path.push_back(velocity);
    above_obstacle_1_path.push_back(acceleration);
    above_obstacle_1_path.push_back(0);

    for (int i = 0; i < place_obstacle_1.size(); i++)
        place_obstacle_1_path.push_back(place_obstacle_1[i]);
    place_obstacle_1_path.push_back(velocity);
    place_obstacle_1_path.push_back(acceleration);
    place_obstacle_1_path.push_back(0);

    path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_obstacle_path});
    path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_obstacle_1_path});
    path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, place_obstacle_1_path});

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path2);
    }

    if (!control_state->stop) {
        gripper_open_sync(gripper, control_state, 140);
    }

    std::vector<double> home_path;
    for (int i = 0; i < above_arena_j.size(); i++)
        home_path.push_back(above_arena_j[i]);
    home_path.push_back(velocity);
    home_path.push_back(acceleration);
    home_path.push_back(0);

    ur_rtde::Path path3;
    path3.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_obstacle_1_path});
    path3.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, home_path});

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path3);
    }

    if (!control_state->stop) {
        moveJ_async(robot_control, control_state, out_of_camera_j, 1.2, 1.0);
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

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()){
            int action = queue->pop();
            if (action == GoHome) {
                std::vector<double> home_j = {0.240322, -1.8224, 1.57128, -2.9112, -1.8073, -1.47553};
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

                std::vector<double> home_j = {0.240322, -1.8224, 1.57128, -2.9112, -1.8073, -1.47553};
                std::vector<double> clear_shelf = {-1.0802, -1.96873, 1.16649, -0.916983, -1.15136, -0.928407};
                std::vector<double> close_to_ball_dispensor = {-2.5463, -2.12161, 1.16651, -0.916947, -1.15138, -0.928419};
                std::vector<double> grap_tcp = {0.00209015, 0.298193, 1.0572, -2.62833, -0.0229904, -7.00752e-05};
                std::vector<double> close_to_ball_tcp = {0.00449163, 0.270184, 1.10409, -2.62838, -0.0229149, 4.93617e-05};
                
                // move to grab ball
                // TODO: check initial conditions before every move
                // if (!control_state->stop) {   
                //     moveJ_async(&grimlock_control, control_state, home_j, 2.0, 1.5);
                // }
                grimlock_control.moveJ(home_j, 2.0, 1.5, false);
                
                if (!control_state->stop) {
                    moveJ_async(&grimlock_control, control_state, clear_shelf, 2.0, 1.5);}
                if (!control_state->stop) {
                    moveJ_async(&grimlock_control, control_state, close_to_ball_dispensor, 1.5, 1.0);}
                if (!control_state->stop) {
                    moveL_async(&grimlock_control, control_state, grap_tcp, 0.5, 0.5);}

                // grabbing 
                if (!control_state->stop) {
                    gripper_close_async(&gripper, control_state);
                }

                // move back home 
                if (!control_state->stop) {
                    moveL_async(&grimlock_control, control_state, close_to_ball_tcp, 0.5, 0.5);}
                if (!control_state->stop) {
                    moveJ_async(&grimlock_control, control_state, clear_shelf, 1.5, 1.0);}
                if (!control_state->stop) {
                    moveJ_async(&grimlock_control, control_state, home_j, 2.0, 1.5);}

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


void optimus_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue)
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
    gripper.setSpeed(0.7);
    gripper.move(70);

    std::vector<double> above_arena_j = {-1.4784882704364222, -1.4564135831645508, -1.3549933433532715, -1.900963922540182, 1.5698461532592773, 0.07291722297668457};
    std::vector<double> out_of_camera_j = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()){
            int action = queue->pop();  
            if (action == GoHome) {
                robot_control.moveJ(out_of_camera_j, 0.8, 0.6, true);  
            }
            if (action == GoAboveArena) {
                robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
            }

            if (action == GrabBall) {
                
                // move to ball location 
                std::vector<double> ball_tcp = {-0.09592771218895824, 0.2806866730425414, 1.0315239613763585, -2.5221402329340226, 0.1838843948071184, -0.16709947329660702};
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
                    moveJ_async(&robot_control, control_state, out_of_camera_j, 1.2, 1.2);
                }
            }

            if (action == MoveRampLeft) {
                gripper.move(140);
                gripper.waitForMotionComplete();
                std::vector<double> obstacle_state_0 = {0.5441168178563583, -0.6831037447872875, 0.33033822658734835, 1.4208619237049016, 2.801838819076234, -1.659467504756093e-05};
                std::vector<double> obstacle_state_1 = {-0.6102562652192847, -0.5899235378479807, 0.3302098862905253, -1.2668802171023967, 2.855494475394307, 0.019677572191730903};

                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
                gripper.move(70);
                gripper.waitForMotionComplete();

            }

            if (action == MoveRampRight) {
                gripper.move(140);
                gripper.waitForMotionComplete();
                std::vector<double> obstacle_state_0 = {-0.6124250527604702, -0.5930818275370264, 0.3302098862905253, -1.1915070871291948, 2.9068254620867546, 0.00010283973105144961};
                std::vector<double> obstacle_state_1 = {0.5441168178563583, -0.6831037447872875, 0.33033822658734835, 1.4208619237049016, 2.801838819076234, -1.659467504756093e-05};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
                gripper.move(70);
                gripper.waitForMotionComplete();

            }
        }
    }
    
    robot_control.stopScript();
    printf("Robot thread exit\n");
}


void bumblebee_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue) 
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


void grimlock_robot_process(const char* ip, ControlState* control_state, TSQueue<int>* queue) {
    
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
    std::cout << "OpenPosition: " << gripper.getOpenPosition() << "  ClosedPosition: " << gripper.getClosedPosition() << std::endl;
    // We preset force and and speed so we don't need to pass it to the following move functions
    gripper.setForce(0.3);
    gripper.setSpeed(0.5);
    gripper.move(70);
    std::vector<double> above_arena_j = {-1.0392091909991663, -1.4036839765361329, -1.4960312843322754, -1.8135763607420863, 1.5699734687805176, 0.5319104194641113};
    std::vector<double> out_of_camera_j = {0.39556360244750977, -1.7887522182860316, -0.16179800033569336, -1.654752870599264, -0.1336286703692835, -0.3313959280597132};
    std::vector<double> out_of_camera_j_left = {-1.960731331502096, -2.0644575558104457, 0.45750219026674444, -1.6547571621336878, -0.1336734930621546, -0.33143550554384404};

    while (control_state->activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        while (!queue->empty()) {
            int action = queue->pop();   
            if (action == GoHome) {
                robot_control.moveJ(out_of_camera_j, 0.8, 0.6, true);  
            }
            if (action == GoHomeLeft) {
                robot_control.moveJ(out_of_camera_j_left, 0.8, 0.6, true);  
            }
            if (action == GoAboveArena) {
                robot_control.moveJ(above_arena_j, 0.8, 0.6, true);  
            }
            if (action == ObstacleMoveRight) {
                // move to ball location 
                // move above the obstacle
                // std::vector<double> obstacle_state_0 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, -0.9395557807565789, 2.997425042446853, -0.0014588180069705916};
                std::vector<double> obstacle_state_0 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
                std::vector<double> obstacle_state_1 = {0.05211269270881355, -0.977352942678405, 0.3229216833397347, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }
            if (action == ObstacleMoveLeft) {
                // move to ball location 
                std::vector<double> obstacle_state_0 = {0.05211269270881355, -0.977352942678405, 0.3229216833397347, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
                std::vector<double> obstacle_state_1 = {0.19180328213699616, -1.1830873712860914, 0.3253945283673697, 0.00019584531953032399, 3.1396856342853976, 0.007965485191037796};
                move_arena_obstacle(&robot_control, &gripper, control_state, above_arena_j, obstacle_state_0, obstacle_state_1, out_of_camera_j);
            }
            if (action == GrabBall) {
                
                // move to ball location 
                std::vector<double> ball_tcp = {-0.09515541835134515, 0.28330447055535884, 1.0206619055003239, -2.5222536864981753, 0.18381825968080992, -0.16709431889891618};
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

            if (action == GrabRampShelf) {
                std::vector<double> ramp_shelf = {0.5724182529579154, 0.25564019454460146, 1.007907787848643, 3.1415182183937462, 0.020879725541594257, 0.0056092532501796485};
                std::vector<double> above_ramp_shelf(ramp_shelf.begin(), ramp_shelf.end());
                above_ramp_shelf[2] = above_ramp_shelf[2] + 0.1;

                std::vector<double> out_of_camera_j_path(out_of_camera_j.begin(), out_of_camera_j.end());
                std::vector<double> above_ramp_shelf_path(above_ramp_shelf.begin(), above_ramp_shelf.end());
                std::vector<double> ramp_shelf_path(ramp_shelf.begin(), ramp_shelf.end());

                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(0);

                above_ramp_shelf_path.push_back(0.8);
                above_ramp_shelf_path.push_back(0.6);
                above_ramp_shelf_path.push_back(0);

                ramp_shelf_path.push_back(0.8);
                ramp_shelf_path.push_back(0.6);
                ramp_shelf_path.push_back(0);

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

                std::vector<double> above_ramp_shelf_low(ramp_shelf.begin(), ramp_shelf.end());
                above_ramp_shelf_low[2] = above_ramp_shelf_low[2] + 0.02;

                std::vector<double> above_ramp_shelf_low_path(above_ramp_shelf_low.begin(), above_ramp_shelf_low.end());
                above_ramp_shelf_low_path.push_back(0.8);
                above_ramp_shelf_low_path.push_back(0.6);
                above_ramp_shelf_low_path.push_back(0);

                std::vector<double> clear_off_shelf = {0.6230085369259406, -0.06987777070668345, 1.0243170331168634, 3.035680637918934, -0.8049897476367348, 0.005334740899866166};
                std::vector<double> clear_off_shelf_path(clear_off_shelf.begin(), clear_off_shelf.end());
                clear_off_shelf_path.push_back(0.8);
                clear_off_shelf_path.push_back(0.6);
                clear_off_shelf_path.push_back(0);

                std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
                above_arena_j_path.push_back(0.8);
                above_arena_j_path.push_back(0.6);
                above_arena_j_path.push_back(0);

                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_shelf_low_path});
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, clear_off_shelf_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});

                if (!control_state->stop) {
                    move_path_async(&robot_control, control_state, path2);
                }
            }

            if (action == PlaceRampArena) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {0.14012438798689, -0.5821294100839814, 0.32752755896232155, 9.032759929326267e-05, -3.1415415898433214, -0.00019261688557431142};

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

                if (!control_state->stop) {
                    gripper_open_sync(&gripper, control_state, 140);
                }

                std::vector<double> above_arena_j_path(above_arena_j.begin(), above_arena_j.end());
                above_arena_j_path.push_back(0.8);
                above_arena_j_path.push_back(0.6);
                above_arena_j_path.push_back(0);
                
                std::vector<double> out_of_camera_j_path(out_of_camera_j.begin(), out_of_camera_j.end());
                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(1.2);
                out_of_camera_j_path.push_back(0);

                // move up and then go home 
                ur_rtde::Path path2;
                path2.addEntry({PathEntry::MoveL, PathEntry::PositionTcpPose, above_ramp_t_path});
                path2.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, above_arena_j_path});
                path.addEntry({PathEntry::MoveJ, PathEntry::PositionJoints, out_of_camera_j_path});
            }


            if (action == GiveBall) {
                std::vector<double> drop_ball_t; 
                drop_ball_t = {0.14012911977911227, -0.5821583612758228, 0.39649682575856534, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};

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
                    drop_ball_t = {0.14012911977911227, -0.5821583612758228, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 1) {
                    drop_ball_t = {-0.20425455396001496, -0.8824986473232735, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
                } else if (control_state->ball_idx % 3 == 2) {
                    drop_ball_t = {0.34661205265437794, -0.9786488193979884, 0.2878901251085676, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655};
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
                    moveJ_async(&robot_control, control_state, out_of_camera_j_left, 1.2, 1.2);
                }
            }
        }
    }
    
    robot_control.stopScript();
    printf("Robot thread exit\n");
}


#endif
