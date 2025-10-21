#include "global.h"
double joint_position[21]{0}; // last dimension for the gripper
mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
vec3 rig2mujoco_tv = {0, 0, 350};

std::atomic<Cmd> g_cmd{Cmd::IDLE};
std::atomic<double> g_speed_mag{0.15};
std::atomic<int> g_selected_robot{0}; // 0,1,2 for 3 robots

std::atomic<CalibState> calib_state{CalibIdle};
std::atomic<ArmRobotState> g_robot_state[3] = {RobotIdle, RobotIdle, RobotIdle};
std::mutex g_robot_mutex[3];
