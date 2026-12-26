// climb.h — ClimbTask: which robot can hold a ball at a point of the arena,
// and which of them is closest.
//
// Coordinates are indigo's arena frame (mm, origin at the arena centre, z the
// gripper tip's height above the arena top), as in the trials' ball positions.
// Reach is decided on this computer, so the GUI can answer while the target is
// dragged: the UR10e's analytic inverse kinematics with the tool pointing
// straight down and the 245 mm gripper offset, for the target and for the
// point 100 mm above it that give_ball and drop_ball pass through. Collisions
// (the arena edge, platforms, the shelter, other robots) are not checked.
#ifndef CLIMB_H
#define CLIMB_H
#include "robot_base.h"

struct ClimbReach {
    bool reach[3];    // robot i can hold the ball there
    bool active[3];   // robot i's thread is running (hardware activated)
    float dist_mm[3]; // horizontal distance from robot i's base to the target
    int robot;        // the closest active robot that can reach it; -1: none
};

ClimbReach climb_reach(const RobotRig *rig, vec3 target_mm);

// The robot's base in the arena frame (mm), from its calibration.
vec3 climb_robot_base_mm(const RobotData *robot);

// The UR10e can put its tool point at (x, y, z) in its base frame (m) with the
// tool pointing straight down, away from the fully stretched elbow.
bool ur10e_tool_down_reachable(double x, double y, double z);

#endif
