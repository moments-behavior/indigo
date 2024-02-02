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

static int    FLAG_UP           = 1;
static int    FLAG_DOWN         = -1;
static int    ID_AXIS_X         = 0;
static int    ID_AXIS_Y         = 1;
static int    ID_AXIS_Z         = 2;
static int    ID_AXIS_RX        = 3;
static int    ID_AXIS_RY        = 4;
static int    ID_AXIS_RZ        = 5;
static int    ID_AXIS_J1        = 0;
static int    ID_AXIS_J2        = 1;
static int    ID_AXIS_J3        = 2;
static int    ID_AXIS_J4        = 3;
static int    ID_AXIS_J5        = 4;
static int    ID_AXIS_J6        = 5;


struct PathPoint {
    double* pos;
    PathEntry::eMoveType mov_type;
    PathEntry::ePositionType pos_type;
    f32 vel;
    f32 acc;
    f32 blend = 0;
};

enum ActionPrimitives {
    OpenGripper,
    CloseGripper,
    StopJ,
    GetRobotState,
    GoHome,
    GoNeutral,
    GoFold,
    GoZero,
    GrabBalls,
    GoPickTop,
    DescendToPick,
    DescendToReacquireBall,
    GoTableMid,
    GoDoorStep,
    GoRandNear,
    GoRandFar,
    GoUp,
    GoDown,
    GoPlace,
    GoPick,
    GoToTargetPoseWrtRig,
    GoToTargetPoseWrtBase,
    JogZPlus,
    JogZMinus,
    JogYPlus,
    JogYMinus,
    JogXPlus,
    JogXMinus,
    JogRZPlus,
    JogRZMinus,
    JogRYPlus,
    JogRYMinus,
    JogRXPlus,
    JogRXMinus,
    JogJ1Plus,
    JogJ1Minus,
    JogJ2Plus,
    JogJ2Minus,
    JogJ3Plus,
    JogJ3Minus,
    JogJ4Plus,
    JogJ4Minus,
    JogJ5Plus,
    JogJ5Minus,
    JogJ6Plus,
    JogJ6Minus,
};


struct ControlState {
    bool activate;
    bool offline_mode;
    bool stop;
    bool jogging;
    bool is_dashboard_connected;

};

//TODO: add a startup sequence to poll all these values and set them
struct RobotPoseInfo{
    f32  joint_position[7]{0}; //last one for the gripper
    f32  tcp_wrt_base[6]{0};
    f32  tcp_wrt_rig[6]{0};
    f32  tcp_wrt_rig_pick[6]{0};
    f32  tcp_wrt_rig_place[6]{0};
};

void print_status(int status);
void moveJ_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<double>& joint_psn, double speed, double acceleration);
void moveL_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<double>& tcp, double speed, double acceleration);
void moveJ_path_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, std::vector<std::vector<double>>& path);
void move_path_async(RTDEControlInterface* ur_robot_control, ControlState* control_state, ur_rtde::Path& path);
void gripper_close_async(RobotiqGripper* gripper, ControlState* control_state);
void gripper_open_sync(RobotiqGripper* gripper, ControlState* control_state, int open_mm);
std::vector<double> make_path_entry(std::vector<double>& entry_tcp, f32 velocity, f32 acceleration, f32 blend);
Path create_a_path(std::vector<PathPoint> path_pts);
void move_arena_obstacle(RTDEControlInterface* robot_control, RobotiqGripper* gripper, ControlState* control_state, std::vector<double>& above_arena_j, std::vector<double>& obstacle_state_0, std::vector<double>& obstacle_state_1, std::vector<double>& out_of_camera_j);
#endif
