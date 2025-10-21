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

#endif // GLOBAL_H
