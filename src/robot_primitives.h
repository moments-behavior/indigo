#ifndef ROBOTPRIMITIVES
#define ROBOTPRIMITIVES

#include "global.h"
#include "robot_base.h"
#include "robot_control.h"
#include "robot_gripper.h"

void tcp_from(RTDEControlInterface *robot_control, double *to_tcp,
              double *from_tcp, vec3 *xyz, f32 *rz, bool skip_z = false);

void sync_virtual_robot_thread(RTDEReceiveInterface *robot_receive,
                               RobotGripper *robot_gripper,
                               double *joint_position, RobotData *robot);

void grab_jet_board(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, double *out_of_camera_j_low,
                    double *grab_jet_board_j, double *remove_jet_board_j,
                    double *jet_board_clean_j, double *jet_board_init_j,
                    f32 robot_speed, f32 robot_acc);

void ball_movement(RTDEControlInterface *robot_control, RobotGripper *gripper,
                   ControlState *control_state,
                   double (*robot_stop_locations_tcp)[6], int rows,
                   f32 robot_speed, f32 robot_acc);

void board_movement(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state,
                    double (*robot_stop_locations_tcp)[6], int rows,
                    f32 robot_speed, f32 robot_acc);

void put_jet_board_back(RTDEControlInterface *robot_control,
                        RobotGripper *gripper, ControlState *control_state,
                        double *out_of_camera_j_low, double *grab_jet_board_j,
                        double *remove_jet_board_j, double *jet_board_clean_j,
                        double *jet_board_init_j, f32 robot_speed,
                        f32 robot_acc);

void grab_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, double *out_of_camera_j_low,
               double *ball_to_dispenser_tcp, double *ball_tcp,
               double *above_arena_j, f32 robot_speed, f32 robot_acc,
               int gripper_width);

void go_above_arena(RTDEControlInterface *robot_control,
                    RTDEReceiveInterface *robot_receive,
                    ControlState *control_state, double *above_arena_j,
                    f32 robot_speed, f32 robot_acc);

void go_home(RTDEControlInterface *robot_control,
             RTDEReceiveInterface *robot_receive, ControlState *control_state,
             double *out_of_camera_j_low, f32 robot_speed, f32 robot_acc);

void give_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, RobotTCP *robot_tcp,
               double *current_object_tcp, double *above_arena_tcp,
               f32 robot_speed, f32 robot_acc);

void drop_ball(RTDEControlInterface *robot_control, RobotGripper *gripper,
               ControlState *control_state, double *current_tcp,
               double *above_arena_j, double *out_of_camera_j_low,
               f32 robot_speed, f32 robot_acc);

void drop_ball_no_retreat(RTDEControlInterface *robot_control,
                          RobotGripper *gripper, ControlState *control_state,
                          double *current_tcp, f32 robot_speed, f32 robot_acc);

void grab_object_floor(RTDEControlInterface *robot_control,
                       RobotGripper *gripper, ControlState *control_state,
                       double *out_of_camera_j_low, double *object_floor_tcp,
                       double *above_arena_j, f32 robot_speed, f32 robot_acc,
                       int gripper_width);

void put_object_floor(RTDEControlInterface *robot_control,
                      RobotGripper *gripper, ControlState *control_state,
                      double *out_of_camera_j_low, double *ramp_floor_tcp,
                      double *above_arena_j, f32 robot_speed, f32 robot_acc,
                      int gripper_width);

void pick_up_object(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, double *above_arena_j,
                    double *current_ramp_tcp, f32 robot_speed, f32 robot_acc,
                    int gripper_width);

void place_object_at(RTDEControlInterface *robot_control, RobotGripper *gripper,
                     ControlState *control_state, RobotTCP *robot_tcp,
                     double *current_ramp_tcp, double *out_of_camera_j_low,
                     double *above_arena_j, double *above_arena_tcp,
                     f32 robot_speed, f32 robot_acc, int gripper_width);

void place_object_at_then_home(
    RTDEControlInterface *robot_control, RobotGripper *gripper,
    ControlState *control_state, RobotTCP *robot_tcp, double *current_ramp_tcp,
    double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
    f32 robot_speed, f32 robot_acc, int gripper_width);

void place_ball_on(RTDEControlInterface *robot_control, RobotGripper *gripper,
                   ControlState *control_state, RobotTCP *robot_tcp,
                   double *drop_ball_tcp, double *above_arena_tcp,
                   f32 robot_speed, f32 robot_acc);

void replace_object(RTDEControlInterface *robot_control, RobotGripper *gripper,
                    ControlState *control_state, RobotTCP *robot_tcp,
                    double *current_ramp_tcp, double *out_of_camera_j_low,
                    double *above_arena_j, double *above_arena_tcp,
                    f32 robot_speed, f32 robot_acc, int gripper_width);

void replace_object_then_home(
    RTDEControlInterface *robot_control, RobotGripper *gripper,
    ControlState *control_state, RobotTCP *robot_tcp, double *current_ramp_tcp,
    double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
    f32 robot_speed, f32 robot_acc, int gripper_width);

void replace_object_from_drop(
    RTDEControlInterface *robot_control, RobotGripper *gripper,
    ControlState *control_state, RobotTCP *robot_tcp, double *current_ramp_tcp,
    double *out_of_camera_j_low, double *above_arena_j,
    f32 robot_speed, f32 robot_acc, int gripper_width);

void get_pose(RTDEReceiveInterface *robot_receive, mat3 rotation_matrix,
              vec3 tvec);

void empty_container(RTDEControlInterface *robot_control, RobotGripper *gripper,
                     ControlState *control_state, double *current_ramp_tcp,
                     double *above_arena_j, double *empty_container_0_j,
                     double *empty_container_1_tcp, f32 robot_speed,
                     f32 robot_acc, int gripper_width);

#endif
