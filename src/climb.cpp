// climb.cpp — see climb.h.
#include "climb.h"
#include <cmath>

// UR10e DH parameters (m) and the Robotiq gripper's tool offset (README).
static const double kD1 = 0.1807, kA2 = -0.6127, kA3 = -0.57155, kD4 = 0.17415,
                    kD5 = 0.11985, kD6 = 0.11655;
static const double kToolOffset = 0.245;
// Keep the elbow at least this far from straight: a fully stretched arm is
// singular and moves slowly and unpredictably there.
static const double kMinElbowRad = 8.0 * M_PI / 180.0;
// give_ball approaches from, and drop_ball leaves to, this far above the target.
static const float kApproachMm = 100.0f;

// 4x4 homogeneous transforms, row-major.
struct M4 {
    double m[4][4];
};
static M4 mul(const M4 &a, const M4 &b) {
    M4 r = {};
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            for (int k = 0; k < 4; k++)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}
static M4 rigid_inverse(const M4 &a) { // [R p; 0 1]^-1 = [R' -R'p; 0 1]
    M4 r = {};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[j][i];
        for (int j = 0; j < 3; j++)
            r.m[i][3] -= a.m[j][i] * a.m[j][3];
    }
    r.m[3][3] = 1;
    return r;
}
static M4 dh(double a, double alpha, double d, double theta) {
    const double ca = std::cos(alpha), sa = std::sin(alpha),
                 ct = std::cos(theta), st = std::sin(theta);
    M4 r = {{{ct, -st * ca, st * sa, a * ct},
             {st, ct * ca, -ct * sa, a * st},
             {0, sa, ca, d},
             {0, 0, 0, 1}}};
    return r;
}

// The UR analytic inverse kinematics (as in Hawkins, "Analytic inverse
// kinematics for the Universal Robots UR-5/UR-10 arms"), stopped once one of
// its 8 solutions exists; checked against forward kinematics. Joint limits are
// not checked: every UR10e joint turns +-360 degrees.
bool ur10e_tool_down_reachable(double x, double y, double z) {
    // the flange pose, tool pointing down (a half turn about base x)
    M4 T06 = {{{1, 0, 0, x}, {0, -1, 0, y}, {0, 0, -1, z + kToolOffset}, {0, 0, 0, 1}}};
    const double p5x = T06.m[0][3] - kD6 * T06.m[0][2],
                 p5y = T06.m[1][3] - kD6 * T06.m[1][2];
    const double r = std::hypot(p5x, p5y);
    if (r <= std::fabs(kD4) + 1e-6)
        return false; // inside the shoulder's offset cylinder
    const double psi = std::atan2(p5y, p5x), phi = std::acos(kD4 / r);
    for (int s1 = -1; s1 <= 1; s1 += 2) {
        const double th1 = psi + s1 * phi + M_PI / 2;
        const double s = std::sin(th1), c = std::cos(th1);
        const double c5 = (T06.m[0][3] * s - T06.m[1][3] * c - kD4) / kD6;
        if (std::fabs(c5) > 1.0)
            continue;
        for (int s5 = -1; s5 <= 1; s5 += 2) {
            const double th5 = s5 * std::acos(c5);
            const double sn5 = std::sin(th5);
            if (std::fabs(sn5) < 1e-6)
                continue; // wrist singular
            const double th6 =
                std::atan2((-T06.m[0][1] * s + T06.m[1][1] * c) / sn5,
                           (T06.m[0][0] * s - T06.m[1][0] * c) / sn5);
            const M4 T01 = dh(0, M_PI / 2, kD1, th1);
            const M4 T46 = mul(dh(0, -M_PI / 2, kD5, th5), dh(0, 0, kD6, th6));
            const M4 T14 = mul(mul(rigid_inverse(T01), T06), rigid_inverse(T46));
            const double px = T14.m[0][3], py = T14.m[1][3];
            const double c3 = (px * px + py * py - kA2 * kA2 - kA3 * kA3) /
                              (2 * kA2 * kA3);
            if (std::fabs(c3) <= std::cos(kMinElbowRad))
                return true;
        }
    }
    return false;
}

vec3 climb_robot_base_mm(const RobotData *robot) {
    return inverse_coordinate_transfer(robot->rotation_matrix, robot->tvec,
                                       (vec3){0, 0, 0});
}

static bool robot_can_hold_at(const RobotData *robot, vec3 world_mm) {
    for (int k = 0; k < 2; k++) {
        vec3 p = world_mm;
        p.z += k * kApproachMm;
        vec3 pr = coordinate_transfer(robot->rotation_matrix, robot->tvec, p);
        if (!ur10e_tool_down_reachable(pr.x / 1000.0, pr.y / 1000.0,
                                       pr.z / 1000.0))
            return false;
    }
    return true;
}

ClimbReach climb_reach(const RobotRig *rig, vec3 target_mm) {
    ClimbReach out;
    out.robot = -1;
    float best = 1e30f;
    for (int i = 0; i < 3; i++) {
        const RobotData *robot = &rig->robots[i];
        vec3 base = climb_robot_base_mm(robot);
        out.dist_mm[i] = std::hypot(target_mm.x - base.x, target_mm.y - base.y);
        out.reach[i] = robot_can_hold_at(robot, target_mm);
        out.active[i] = i < (int)rig->num_robots && robot->control_state.activate;
        if (out.reach[i] && out.active[i] && out.dist_mm[i] < best) {
            best = out.dist_mm[i];
            out.robot = i;
        }
    }
    return out;
}
