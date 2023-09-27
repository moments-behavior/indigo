#ifndef ROBOTCONTROLLER
#define ROBOTCONTROLLER
#include "utility.h"
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/robotiq_gripper.h>
#include <iostream>
#include <string>
#include "math.h"

using namespace ur_rtde;
using namespace std::chrono;


enum ActionPrimitives {
    UpdateRampTcp, SyncRTDE, ButtonBallRetract, ButtonBallPrepare, ButtonBallDrop, GetNewBall, ReplaceObject, PickUpRampAt, PlaceRampAt, GoHome, GiveBall, PickUpRamp, PickUpBall, PlaceRampArena, GrabRampShelf, PutRampShelf, GoHomeLeft, GoAboveArena, PlaceBallArena, GoWorksurface, OpenGripper, CloseGripper, StopJ, StopL, GrabBall, PlaceBallRamp, DropBall, InitiateJogging, JogUp, StopJogging, GetPose, PoseTrans, ObstacleMoveRight, ObstacleMoveLeft, ObstacleMoveForward, ObstacleMoveBack, InitialObstacleLocation, EndOfIdentification, MoveRampLeft, MoveRampRight, PlaceBallRampRight, PlaceBallRampLeft
};

struct ControlState {
    bool activate = false;
    int ball_idx = 0;
    int ramp_state = 0;
    bool simple_task = true;
    bool stop = false;
    bool jogging = false;
    int robot_state = 10;
    int last_action;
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



static const char *ActionPrimitivesStr[] = {"UpdateRampTcp", "SyncRTDE", "ButtonBallRetract", "ButtonBallPrepare", "ButtonBallDrop", "GetNewBall", "ReplaceObject", "PickUpRampAt", "PlaceRampAt", "GoHome", "GiveBall", "PickUpRamp", "PickUpBall", "PlaceRampArena", "GrabRampShelf", "PutRampShelf", "GoHomeLeft", "GoAboveArena", "PlaceBallArena", "GoWorksurface", "OpenGripper", "CloseGripper", "StopJ", "StopL", "GrabBall", "PlaceBallRamp", "DropBall", "InitiateJogging", "JogUp", "StopJogging", "GetPose", "PoseTrans", "ObstacleMoveRight", "ObstacleMoveLeft", "ObstacleMoveForward", "ObstacleMoveBack", "InitialObstacleLocation", "EndOfIdentification", "MoveRampLeft", "MoveRampRight", "PlaceBallRampRight", "PlaceBallRampLeft"};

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

inline std::vector<double> make_path_entry(std::vector<double>& entry_tcp, f32 velocity, f32 acceleration, f32 blend)
{   
    std::vector<double> path_entry(entry_tcp.begin(), entry_tcp.end());
    path_entry.push_back(velocity);
    path_entry.push_back(acceleration);
    path_entry.push_back(blend);
    return path_entry;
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

#endif
