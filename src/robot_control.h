#ifndef ROBOTCONTROLLER
#define ROBOTCONTROLLER
#include "utility.h"
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/dashboard_client.h>
#include <iostream>
#include <string>
#include "math.h"

using namespace ur_rtde;
using namespace std::chrono;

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
    Starting,
    GoHome, 
    GoTableMid, 
    GoDoorStep,
    GoRandNear,
    GoRandMid,
    GoRandFar,
    GoUp,
    GoDown,
    OpenGripper, 
    CloseGripper, 
    StopJ, 
    StopL, 
    JogUp, 
    StopJogging, 
    GetPoseJ, 
    GetPoseP,
    ToggleTeachMode
    
};

static const char *ActionPrimitivesStr[] = {
    "Starting",
    "GoHome", 
    "GoTableMid",
    "GoDoorStep",
    "GoRandNear",
    "GoRandMid",
    "GoRandFar",    
    "GoUp",
    "GoDown",
    "OpenGripper",
    "CloseGripper",
    "StopJ",
    "StopL",
    "JogUp",
    "StopJogging",
    "GetPoseJ",
    "GetPoseP",
    "ToggleTeachMode"
};

struct ControlState {
    bool activate = false;    
    bool teachmode = false;        
    bool stop = false;
    bool jogging = false;
    bool joycontrol = false;
    bool end_thread = false;
    int robot_state = 0;
    u_int32_t safety_status = 0;
    bool forbidden_transition = true;
    std::vector<double> joint_psn;
    std::vector<double> tcp_psn;
    ActionPrimitives current = Starting;
    ActionPrimitives target = Starting;
    bool valid_move = false;
    
};



void toggle_teach_mode(RTDEControlInterface* robot_control, ControlState* control_state)
{

    // // Wait for start of asynchronous operation
    // while (robot_control->getAsyncOperationProgress() < 0)
    // {
    //     std::this_thread::sleep_for(std::chrono::milliseconds(10));
    // }
    // while (robot_control->getAsyncOperationProgress() >= 0)
    // {
        // if (!control_state->stop) {
        //     std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        // }
        // else
        // {
            if(control_state->teachmode) 
            {
                robot_control->endTeachMode();
                control_state->teachmode = false;
                std::cout << "disengaging teach mode" << std::endl;         
                return;
            }
            else
            {
                robot_control->teachMode();
                control_state->teachmode = true;
                std::cout << "engaging teach mode" << std::endl;         
                return;
            }
        // }
    // }
    // std::cout << "end: " << robot_control->getAsyncOperationProgress() << std::endl;

}

void get_pos_joints(RTDEReceiveInterface* robot_receive, ControlState* control_state)
{    
    control_state->joint_psn = robot_receive->getActualQ();  
    std::cout << "joint_psn read for introspect"  << std::endl;  
}

void get_pos_joints(RTDEReceiveInterface* robot_receive, std::vector<double>& joint_psn)
{    
    joint_psn = robot_receive->getActualQ();
    std::cout << "joint_psn read for rnd"  << std::endl;  
}

void get_pos_tcp(RTDEReceiveInterface* robot_receive, ControlState* control_state)
{    
    control_state->tcp_psn = robot_receive->getActualTCPPose();  
}

void get_pos_tcp(RTDEReceiveInterface* robot_receive, std::vector<double>& tcp_psn)
{    
    tcp_psn = robot_receive->getActualTCPPose();  
}

void moveJ_async(RTDEControlInterface* robot_control, ControlState* control_state, std::vector<double>& joint_psn, double speed, double acceleration)
{

    std::cout << "before start: " << robot_control->getAsyncOperationProgress() << std::endl;
    robot_control->moveJ(joint_psn, speed, acceleration, true);  


    // Wait for start of asynchronous operation
    while (robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            robot_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << robot_control->getAsyncOperationProgress() << std::endl;
}

void moveJ_IK_async(RTDEControlInterface* robot_control, ControlState* control_state, std::vector<double>& tcp_psn, double speed, double acceleration)
{

    std::cout << "before start: " << robot_control->getAsyncOperationProgress() << std::endl;
    robot_control->moveJ_IK(tcp_psn, speed, acceleration, true);  


    // Wait for start of asynchronous operation
    while (robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            robot_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << robot_control->getAsyncOperationProgress() << std::endl;
}

void moveL_async(RTDEControlInterface* robot_control, ControlState* control_state, std::vector<double>& tcp, double speed, double acceleration)
{

    std::cout << "before start: " << robot_control->getAsyncOperationProgress() << std::endl;
    robot_control->moveL(tcp, speed, acceleration, true);  


    // Wait for start of asynchronous operation
    while (robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            robot_control->stopL(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << robot_control->getAsyncOperationProgress() << std::endl;
}

void moveJ_path_async(RTDEControlInterface* robot_control, ControlState* control_state, std::vector<std::vector<double>>& path)
{

    std::cout << "before start: " << robot_control->getAsyncOperationProgress() << std::endl;
    robot_control->moveJ(path, true);  


    // Wait for start of asynchronous operation
    while (robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async movej started.. " << std::endl;

    while (robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else {
            robot_control->stopJ(1.0);
            std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
    std::cout << "end: " << robot_control->getAsyncOperationProgress() << std::endl;
}

void move_path_async(RTDEControlInterface* robot_control, ControlState* control_state, ur_rtde::Path& path)
{
    std::cout << "Move path asynchronously with progress feedback..." << std::endl;
    std::cout << "before start: " << robot_control->getAsyncOperationProgress() << std::endl;
    robot_control->movePath(path, true);
    std::cout << "after start: " << robot_control->getAsyncOperationProgress() << std::endl;
    // Wait for start of asynchronous operation
    while (robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Async path started.. " << std::endl;
    // Wait for end of asynchronous operation
    int waypoint = -1;
    std::cout << "at beginning: " << robot_control->getAsyncOperationProgress() << std::endl;
    while (robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            int new_waypoint = robot_control->getAsyncOperationProgress();
            if (new_waypoint != waypoint)
            {
                waypoint = new_waypoint;
                std::cout << "Moving to path waypoint " << waypoint << std::endl;
            }
        } else {
            robot_control->stopJ(1.0);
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



#endif
