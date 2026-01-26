#ifndef GLOBAL_H
#define GLOBAL_H
#include "math.h"
#include <array>
#include <atomic>
#include <mutex>
#include <vector>

extern double joint_position_all[21]; // last dimension for the gripper
extern mat3 rig2mujoco_r;
extern vec3 rig2mujoco_tv;

// jogging
enum class Cmd {
    IDLE,
    UP,
    DOWN,
    LEFT,
    RIGHT,
    FORWARD,
    BACKWARD,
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

// Simple UI mode just for this panel
enum class UIMode { Jog, Servo };
enum class ServoKind : int { SpeedL = 0, SpeedJ = 1 };

extern std::array<std::atomic<int>, 3> g_servo_kind_idx; // cast to ServoKind
extern std::array<std::atomic<UIMode>, 3> g_ui_mode;
extern std::array<std::atomic<bool>, 3> g_servo_hold;
extern std::vector<std::array<double, 6>>
    g_servo_target; // [x,y,z,rx,ry,rz] base frame
extern std::vector<std::array<double, 6>> g_servo_target_q; // Joint [q0..q5]

enum class IKStatus : int { Idle = 0, Ok = 1, Fail = 2 };

extern std::array<std::atomic<bool>, 3> g_ik_request;    // UI→thread
extern std::array<std::atomic<IKStatus>, 3> g_ik_status; // thread→UI
extern std::array<std::array<std::atomic<double>, 6>, 3> g_actual_tcp;

#endif // GLOBAL_H
