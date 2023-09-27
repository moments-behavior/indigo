#ifndef COORDINATES
#define COORDINATES
#include "math.h"

vec3 world_to_robot_tcp_transform(mat3 robot_rotation_matrix, vec3 robot_tv, vec3 world_coord)
{
    return (robot_rotation_matrix * world_coord + robot_tv) / 1000.0f;
}

mat3 get_ramp_rotation_matrix(f32 ramp_angle)
{
    vec3 z_axis = {0.0f, 0.0f, 1.0f};
    return mat3_affine_rotate(z_axis, ramp_angle);
}


vec3 get_ramp_grab_xyz_from_marker(vec3 ramp_xyz, f32 ramp_angle)
{
    mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
    vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
    vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

vec3 get_ball_drop_xyz(f32 fx, vec3 ramp_xyz, f32 ramp_angle)
{
    // fx the offset to the marker
    f32 ramp_angle_in_radian = radians(26.57);
    f32 fz = -tan(ramp_angle_in_radian) * (fx);
    fz += 19.05 + 10; // 10 mm for a gap on the ramp, 19.05mm for the height of marker?
    vec3 marker_to_drop = {fx, 0.0f, fz};
    mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
    vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
    return ramp_drop_xyz;
}

#endif
