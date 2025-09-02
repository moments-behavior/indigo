#ifndef ROBOTGRIPPER
#define ROBOTGRIPPER
#include <ur_rtde/robotiq_gripper.h>
using namespace ur_rtde;
#include "robot_control.h"
#include "types.h"

class RobotGripper {
  public:
    RobotGripper(std::string ip, int port_num, bool verbose,
                 double *mujoco_actuator, double *mujoco_actuator_state,
                 bool offline_mode, bool activate);
    void move(f32 pos);
    void active();
    void initialize();
    void set_speed(f32 speed);
    void set_force(f32 force);
    void close();
    void close_async(ControlState *control_state);
    void open_async(ControlState *control_state);
    void open_sync(ControlState *control_state, int open_mm);
    int gripper_unnormalized(f32 x);
    f32 get_position_from_robot();

  private:
    float open_pos;
    float close_pos;
    RobotiqGripper *gripper;
    double *virtual_gripper;
    double *virtual_gripper_velocity;
    bool m_offline_mode;
};
#endif
