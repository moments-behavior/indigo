#ifndef ROBOTGRIPPER
#define ROBOTGRIPPER
#include <ur_rtde/robotiq_gripper.h>
using namespace ur_rtde;
#include "types.h"
#include "robot_control.h"

class RobotGripper
{
public:
    RobotGripper(const char* ip, int port_num, bool verbose, double* mujoco_actuator, double* mujoco_actuator_state, bool offline_mode);
    void move(f32 pos);
    void close();
    void close_async(ControlState* control_state);
    void open_sync(ControlState* control_state, int open_mm);
    f32 getCurrentPosition();
private:
    RobotiqGripper* gripper;
    double* virtual_gripper;
    double* virtual_gripper_velocity;
    bool m_offline_mode;
};
#endif
