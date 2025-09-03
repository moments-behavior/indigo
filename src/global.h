#ifndef GLOBAL_H
#define GLOBAL_H
#include "math.h"
#include <atomic>
#include <mutex>

extern double joint_position[21]; // last dimension for the gripper
extern mat3 rig2mujoco_r;
extern vec3 rig2mujoco_tv;

// jogging
enum class Cmd {
    IDLE,
    UP,
    DOWN,
    LEFT,
    RIGHT,
    GRIPPER_ACTIVATE,
    GRIPPER_OPEN,
    GRIPPER_CLOSE
};

extern std::atomic<Cmd> g_cmd;
extern std::atomic<double> g_speed_mag;
extern std::atomic<int> g_selected_robot;

// Calibration state enumeration
enum CalibState {
    CalibIdle,
    CalibWaitNext,
    CalibNextPose,
    CalibPoseReached,
    CalibDone,
    CalibAbort
};

inline const char *const *enum_names_calib_state() {
    static const char *const names[6] = {"Idle",        "WaitNext", "NextPose",
                                         "PoseReached", "Done",     nullptr};
    return names;
}

// Atomic calibration state (now using CalibState instead of int)
extern std::atomic<CalibState> calib_state;

// Arm Robot States
enum ArmRobotState { RobotIdle, RobotBusy };

// Atomic array for robot states
extern std::atomic<ArmRobotState> g_robot_state[3];

// Mutex array for robot synchronization
extern std::mutex g_robot_mutex[3];

// Robot speed and acceleration
extern float robot_speed;
extern float robot_acc;
extern double empty_container_0_j[3][6];
extern double empty_container_1_tcp[3][6];

// Robot Position Data (Defined in global.cpp)
extern double above_arena_j[3][6];
extern double above_arena_tcp[3][6];
extern double out_of_camera_low_j[3][6];
extern double out_of_camera_low_tcp[3][6];
extern double ramp_floor_tcp[3][6];
extern double long_obstacle_floor_tcp[3][6];
extern double container_floor_tcp[3][6];
extern double ball_tcp_close[3][6];
extern double ball_tcp_far[3][6];
extern double ball_to_dispenser_tcp[6];
extern double grab_board_j[3][6];
extern double grab_jet_board_j[3][6];
extern double remove_jet_board_j[3][6];
extern double jet_board_clean_j[3][6];
extern double jet_board_init_j[3][6];
extern double grimlock_calibration_tcp[34][6];
extern double bumblebee_calibration_tcp[42][6];
extern double ball_calibration[9][6];
// extern double optimus_ball_calibration[6][6];
// extern double grimlock_ball_calibration[6][6];

#endif // GLOBAL_H
