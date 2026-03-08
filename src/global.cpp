#include "global.h"
double joint_position_all[21]{0}; // last dimension for the gripper
mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
vec3 rig2mujoco_tv = {0, 0, 352};

std::atomic<Cmd> g_cmd{Cmd::IDLE};
std::atomic<double> g_speed_mag{0.15};
std::atomic<int> g_selected_robot{0}; // 0,1,2 for 3 robots

std::atomic<CalibState> calib_state{CalibIdle};
std::atomic<ArmRobotState> g_robot_state[3] = {RobotIdle, RobotIdle, RobotIdle};
std::mutex g_robot_mutex[3];

// Per-robot UI state (sized when you click Start Jogging)
std::array<std::atomic<int>, 3> g_servo_kind_idx; // cast to ServoKind
std::array<std::atomic<UIMode>, 3> g_ui_mode;
std::array<std::atomic<bool>, 3> g_servo_hold;
std::vector<std::array<double, 6>>
    g_servo_target; // [x,y,z,rx,ry,rz] base frame
std::vector<std::array<double, 6>> g_servo_target_q; // Joint [q0..q5]
std::array<std::atomic<bool>, 3> g_ik_request;       // UI→thread
std::array<std::atomic<IKStatus>, 3> g_ik_status;    // thread→UI
std::array<std::array<std::atomic<double>, 6>, 3> g_actual_tcp{};
