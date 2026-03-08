#pragma once
#include "global.h"
#include "robot_base.h"
#include "robot_primitives.h"
#include <ur_rtde/dashboard_client.h>
#include <ur_rtde/rtde_control_interface.h>

struct RobotStatus {
    bool power_on;
    bool program_running;
    bool teach_pressed;
    bool power_button;
};

inline RobotStatus decode_robot_status(int mask) {
    return {static_cast<bool>(mask & 0x01), static_cast<bool>(mask & 0x02),
            static_cast<bool>(mask & 0x04), static_cast<bool>(mask & 0x08)};
}

inline std::ostream &operator<<(std::ostream &os, const RobotStatus &st) {
    os << "Power on: " << st.power_on
       << " Program running: " << st.program_running
       << " Teach: " << st.teach_pressed
       << " Power button: " << st.power_button;
    return os;
}

void robot_power_on(RobotRig *robot_rig, int robot_idx);
void robot_power_off(RobotRig *robot_rig, int robot_idx);
void robot_jog(RobotRig *robot_rig, int robot_idx, double *joint_position,
               double *gripper_velocity);
void robot_work(RobotRig *robot_rig, int robot_idx, double *joint_position,
                double *gripper_velocity);
