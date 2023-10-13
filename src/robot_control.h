#ifndef ROBOTCONTROLLER
#define ROBOTCONTROLLER
#include "utility.h"
#include <ur_rtde/robotiq_gripper.h>
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/robotiq_gripper.h>
#include <iostream>
#include <string>
#include "math.h"

using namespace ur_rtde;
using namespace std::chrono;


struct PathPoint {
    double* pos;
    PathEntry::eMoveType mov_type;
    PathEntry::ePositionType pos_type;
    f32 vel;
    f32 acc;
    f32 blend = 0;
};

enum ActionPrimitives {
    UpdateRampTcp, SyncRTDE, ButtonBallRetract, ButtonBallPrepare, ButtonBallDrop, GetNewBall, ReplaceObject, PickUpRampAt, PlaceRampAt, GoHome, GiveBall, PickUpRamp, PickUpBall, PlaceRampArena, GrabRampShelf, PutRampShelf, GoHomeLeft, GoAboveArena, PlaceBallArena, GoWorksurface, OpenGripper, CloseGripper, StopJ, StopL, GrabBall, PlaceBallRamp, DropBall, InitiateJogging, JogUp, StopJogging, GetPose, PoseTrans, ObstacleMoveRight, ObstacleMoveLeft, ObstacleMoveForward, ObstacleMoveBack, InitialObstacleLocation, EndOfIdentification, MoveRampLeft, MoveRampRight, PlaceBallRampRight, PlaceBallRampLeft
};

static const char *ActionPrimitivesStr[] = {"UpdateRampTcp", "SyncRTDE", "ButtonBallRetract", "ButtonBallPrepare", "ButtonBallDrop", "GetNewBall", "ReplaceObject", "PickUpRampAt", "PlaceRampAt", "GoHome", "GiveBall", "PickUpRamp", "PickUpBall", "PlaceRampArena", "GrabRampShelf", "PutRampShelf", "GoHomeLeft", "GoAboveArena", "PlaceBallArena", "GoWorksurface", "OpenGripper", "CloseGripper", "StopJ", "StopL", "GrabBall", "PlaceBallRamp", "DropBall", "InitiateJogging", "JogUp", "StopJogging", "GetPose", "PoseTrans", "ObstacleMoveRight", "ObstacleMoveLeft", "ObstacleMoveForward", "ObstacleMoveBack", "InitialObstacleLocation", "EndOfIdentification", "MoveRampLeft", "MoveRampRight", "PlaceBallRampRight", "PlaceBallRampLeft"};

struct ControlState {
    bool activate = false;
    bool offline_mode = false;
    int ball_idx = 0;
    int ramp_state = 0;
    bool stop = false;
    bool jogging = false;
    int robot_state = 10;
    int last_action;
};

void print_status(int status);
void moveJ_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<double>& joint_psn, double speed, double acceleration);
void moveL_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<double>& tcp, double speed, double acceleration);
void moveJ_path_async(RTDEControlInterface* grimlock_control, ControlState* control_state, std::vector<std::vector<double>>& path);
void move_path_async(RTDEControlInterface* grimlock_control, ControlState* control_state, ur_rtde::Path& path);
void gripper_close_async(RobotiqGripper* gripper, ControlState* control_state);
void gripper_open_sync(RobotiqGripper* gripper, ControlState* control_state, int open_mm);
std::vector<double> make_path_entry(std::vector<double>& entry_tcp, f32 velocity, f32 acceleration, f32 blend);
Path create_a_path(std::vector<PathPoint> path_pts);
void move_arena_obstacle(RTDEControlInterface* robot_control, RobotiqGripper* gripper, ControlState* control_state, std::vector<double>& above_arena_j, std::vector<double>& obstacle_state_0, std::vector<double>& obstacle_state_1, std::vector<double>& out_of_camera_j);
#endif
