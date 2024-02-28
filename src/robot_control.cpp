#include "robot_control.h"

void print_status(int status) 
{
    switch (status)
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

void moveJ_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<double>& joint_psn, double speed, double acceleration)
{

    // start moveJ asynchronously
    ur_robot_control->moveJ(joint_psn, speed, acceleration, true);  

    // Wait for start of asynchronous operation
    while (ur_robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // block until asynchronous operation is finished
    while (ur_robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else 
        {
            ur_robot_control->stopJ(1.0);
            return;
        }
    }
}

void moveL_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<double>& tcp, double speed, double acceleration)
{

    // start moveL asynchronously
    ur_robot_control->moveL(tcp, speed, acceleration, true);  

    // wait for start of asynchronous operation
    while (ur_robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // block until asynchronous operation is finished
    while (ur_robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else 
        {
            ur_robot_control->stopL(1.0);
            // std::cout << "Async path interrupted" << std::endl;
            return;
        }
    }
}

void moveJ_path_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<std::vector<double>>& path)
{

    // start moveJ asynchronously
    ur_robot_control->moveJ(path, true);  

    // Wait for start of asynchronous operation
    while (ur_robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // block until asynchronous operation is finished
    while (ur_robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));  
        }
        else 
        {
            ur_robot_control->stopJ(1.0);
            return;
        }
    }
}

void move_path_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, ur_rtde::Path& path)
{
    // start movePath asynchronously
    ur_robot_control->movePath(path, true);
    
    // Wait for start of asynchronous operation
    while (ur_robot_control->getAsyncOperationProgress() < 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Wait for end of asynchronous operation
    int waypoint = -1;
    while (ur_robot_control->getAsyncOperationProgress() >= 0)
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            int new_waypoint = ur_robot_control->getAsyncOperationProgress();
            if (new_waypoint != waypoint)
            {
                waypoint = new_waypoint;
            }
        } 
        else 
        {
            ur_robot_control->stopJ(1.0);
            return;
        }
    }
}

void move_until_contact(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<double>& tool_speed, std::vector<double>& direction, double acceleration)
{
    bool contact_status = false;
    // start moveUntilContact asynchronously
    contact_status = ur_robot_control->moveUntilContact(tool_speed);//, direction, acceleration);

    // Wait for start of asynchronous operation
    while (!contact_status)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        contact_status = ur_robot_control->moveUntilContact(tool_speed);//, direction, acceleration);
    }
}

void gripper_close_async(RobotiqGripper* gripper, ControlState* control_state)
{
    // gripper close
    gripper->close();
    while (gripper->objectDetectionStatus() == RobotiqGripper::MOVING)
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else 
        {
            return;
        }
    }
    print_status(gripper->objectDetectionStatus());
}

void gripper_open_async(RobotiqGripper* gripper, ControlState* control_state, int open_mm)
{
    // gripper close
    gripper->move(open_mm);
    while (gripper->waitForMotionComplete())
    {
        if (!control_state->stop) 
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else 
        {
            return;
        }
    }
    print_status(gripper->waitForMotionComplete());
}


void gripper_open_sync(RobotiqGripper* gripper, ControlState* control_state, int open_mm)
{
    gripper->move(open_mm);
    int status = gripper->waitForMotionComplete();
    print_status(status);
}

std::vector<double> make_path_entry(std::vector<double>& entry_tcp, f32 velocity, f32 acceleration, f32 blend)
{   
    std::vector<double> path_entry(entry_tcp.begin(), entry_tcp.end());
    path_entry.push_back(velocity);
    path_entry.push_back(acceleration);
    path_entry.push_back(blend);
    return path_entry;
}

std::vector<double> make_path_entry(double* entry_tcp, f32 velocity, f32 acceleration, f32 blend)
{   
    std::vector<double> path_entry;
    for (int i=0; i<6; i++) {
        path_entry.push_back(entry_tcp[i]);
    }
    
    path_entry.push_back(velocity);
    path_entry.push_back(acceleration);
    path_entry.push_back(blend);
    return path_entry;
}

Path create_a_path(std::vector<PathPoint> path_pts)
{
    Path path;
    for(int i = 0; i < path_pts.size(); i++) {
        std::vector<double> path_entry = make_path_entry(path_pts[i].pos, path_pts[i].vel, path_pts[i].acc, path_pts[i].blend);
        path.addEntry({path_pts[i].mov_type, path_pts[i].pos_type, path_entry});
    }
    return path;
}
