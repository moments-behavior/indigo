#ifndef ROBOTPRIMITIVES
#define ROBOTPRIMITIVES

#include "robot_control.h"
#include "robot_gripper.h"
#include "robot_base.h"

void sync_virtual_robot_thread(RTDEReceiveInterface* robot_receive, RobotGripper* robot_gripper,  double* joint_position, RobotData* robot)
{
    while(robot->control_state.activate) {
        if (robot->sync_virtual_robot) {
            std::vector<double> current_joint_pos = robot_receive->getActualQ();
            for (int i=0; i < current_joint_pos.size(); i++) {
                joint_position[i] = current_joint_pos[i];
                robot->current_robot_pose_info.joint_position[i] = current_joint_pos[i];
            }

            if (!robot->control_state.offline_mode) {
                joint_position[6] = robot_gripper->getCurrentPosition();
                robot->current_robot_pose_info.joint_position[6] = joint_position[6];
            }

            std::vector<double> current_tcp_pose = robot_receive->getActualTCPPose();
            for (int i=0; i < current_tcp_pose.size(); i++) {
                robot->current_robot_pose_info.tcp_wrt_base[i] = current_tcp_pose[i];
            }
        }
        // obtain tcp_wrt_rig from tcp_wrt_base
        vec3 tcp_wrt_base = {robot->current_robot_pose_info.tcp_wrt_base[0],
                                robot->current_robot_pose_info.tcp_wrt_base[1],
                                robot->current_robot_pose_info.tcp_wrt_base[2]};
        vec3 tcp_wrt_rig = point_base2rig(&robot->transforms,tcp_wrt_base);
        robot->current_robot_pose_info.tcp_wrt_rig[0] = tcp_wrt_rig.x;
        robot->current_robot_pose_info.tcp_wrt_rig[1] = tcp_wrt_rig.y;
        robot->current_robot_pose_info.tcp_wrt_rig[2] = tcp_wrt_rig.z;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

void go_home(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state, double* out_of_camera_j_low, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home 
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - out_of_camera_j_low[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void go_zero(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state, double* out_of_camera_j_low, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home 
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - out_of_camera_j_low[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void go_to_input_j(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state, double* input_j, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home 
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(actual_joint_q[i] - input_j[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {input_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void go_to_input_tcp(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state, double* input_tcp, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home 
    std::vector<double> actual_tcp = robot_receive->getActualTCPPose();
    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(actual_tcp[i] - input_tcp[i]) > 10e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {input_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void go_delta_z(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state,  f32 robot_speed, f32 robot_acc, double delta_z, int dir_flag=1)
{
    // query the tcp pose
    std::vector<double>current_tcp_pose = robot_receive->getActualTCPPose();    
    std::vector<double>target_tcp_pose = current_tcp_pose;
    target_tcp_pose[2] += delta_z * dir_flag;

    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(current_tcp_pose[i] - target_tcp_pose[i]) > 1e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {&target_tcp_pose[0], PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void jog_tcp(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state,  f32 robot_speed, f32 robot_acc, double delta_val, int axis_id=0,int dir_flag=1)
{
    // query the tcp pose
    std::vector<double>current_tcp_pose = robot_receive->getActualTCPPose();    
    std::vector<double>target_tcp_pose = current_tcp_pose;
    target_tcp_pose[axis_id] += delta_val * dir_flag;

    //need limit checks
    PathPoint p1 = {&target_tcp_pose[0], PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
    std::vector<PathPoint> path0_pts = {p1};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

}

void jog_joints(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state,  f32 robot_speed, f32 robot_acc, double delta_val, int joint_id=0,int dir_flag=1)
{
    // query the tcp pose
    std::vector<double>current_joint_values = robot_receive->getActualQ();    
    std::vector<double>target_joint_values = current_joint_values;
    target_joint_values[joint_id] += delta_val * dir_flag;

    //need limit checks
    PathPoint p1 = {&target_joint_values[0], PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0}; 
    std::vector<PathPoint> path0_pts = {p1};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop) {
        move_path_async(robot_control, control_state, path0);
    }

}



void go_to_ball(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, ControlState* control_state, RobotTransforms *tf, RobotPoseInfo *robot_pose_info, f32 robot_speed, f32 robot_acc,int place_flag)
{

    // calculate the ball position in base space
    vec3 ball_pos_rig = {robot_pose_info->tcp_wrt_rig[0],robot_pose_info->tcp_wrt_rig[1],0.0};
    // vec3 ball_pos_rig = {balls[0].rig_position.x, balls[0].rig_position.y, balls[0].rig_position.z};
    vec3 ball_pos_base = point_rig2base(tf,ball_pos_rig);
    
    // query the tcp pose
    std::vector<double>current_tcp_pose = robot_receive->getActualTCPPose();    
    // hover above the ball
    std::vector<double>ball_hover_pose = current_tcp_pose;        
    ball_hover_pose[0]  = ball_pos_base.x;
    ball_hover_pose[1]  = ball_pos_base.y;
    // ball_hover_pose[3]  = 3.14; // lets not mess with orientations
    // ball_hover_pose[4]  = 0.0;  
    // ball_hover_pose[5]  = 0.0;    
    ball_hover_pose[2]  = 0.21;

    // descend to the ball and surround it 
    std::vector<double>ball_surround_pose = ball_hover_pose;
    ball_surround_pose[2]  = 0.025;

    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(current_tcp_pose[i] - ball_hover_pose[i]) > 1e-3) {
            at_position = false;
            break;
        }
    }

    if (!at_position) {
        PathPoint p1 = {&ball_hover_pose[0], PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
        PathPoint p2 = {&ball_surround_pose[0], PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1,p2};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void tcp_from(RTDEControlInterface* robot_control, double* to_tcp, double* from_tcp, vec3* xyz, f32* rz, bool skip_z=false)
{
    memcpy(to_tcp, from_tcp, 6 * sizeof(double));
    to_tcp[0] = xyz->x;
    to_tcp[1] = xyz->y;
    if (!skip_z) {
        to_tcp[2] = xyz->z;
    }
    
    std::vector<double> to_tcp_vector(to_tcp, to_tcp+6);

    std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *rz};
    to_tcp_vector = robot_control->poseTrans(to_tcp_vector, relative_p);

    for (int i=0; i<6; i++){
        to_tcp[i] = to_tcp_vector[i];
    }
}

void get_robot_state(RTDEReceiveInterface* robot_receive, char* robot_name, RobotTransforms* tf,bool do_poll=true)//, mat3 rotation_matrix, vec3 tvec)
{
    std::vector<double> robot_tcp_pose = robot_receive->getActualTCPPose();
    std::vector<double> robot_joint_q = robot_receive->getActualQ();

    std::cout << robot_name << " robot: joint_q: \t\t"; //<< std::endl;
    for(int i=0; i < robot_joint_q.size(); i++)
        std::cout << robot_joint_q.at(i) << ' ';
    std::cout << std::endl; 

    std::cout << robot_name << " robot: tcp_wrt_base: \t"; // << std::endl;
    for(int i=0; i < robot_tcp_pose.size(); i++)
        std::cout << robot_tcp_pose.at(i) << ' ';
    std::cout << std::endl;

    
    // find the tcp pose in rig coordinates
    vec3 tcp_wrt_base = {robot_tcp_pose[0], robot_tcp_pose[1], robot_tcp_pose[2]};
    vec3 tcp_wrt_rig = point_base2rig(tf,tcp_wrt_base);    
    std::cout << robot_name << " robot: tcp_wrt_rig: \t"; // << std::endl;    
    std::cout << tcp_wrt_rig.x << ' ' << tcp_wrt_rig.y << ' ' << tcp_wrt_rig.z ;;
    std::cout << std::endl;

    
    

    // vec3 tcp_pos = {actual_tcp_pose[0] * 1000.0f, actual_tcp_pose[1] * 1000.0f, actual_tcp_pose[2] * 1000.0f};
    // vec3 rig_tcp_pos = inverse_coordinate_transfer(rotation_matrix, tvec, tcp_pos);
    // printf("rig space: ");
    // print_vec(rig_tcp_pos);
    // printf("\n");

    // vec3 mujoco_tcp_pos = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, rig_tcp_pos);
    // printf("mujoco space: ");
    // print_vec(mujoco_tcp_pos);
    // printf("\n");
}

void go_to_target_pose_wrt_rig(RTDEControlInterface* robot_control, RTDEReceiveInterface* robot_receive, RobotTransforms* tf, ControlState* control_state, vec3 target_tcp_wrt_rig, f32 robot_speed, f32 robot_acc)
{
    std::vector<double> current_tcp_pose = robot_receive->getActualTCPPose();    
    std::vector<double> target_tcp_pose = current_tcp_pose;
    vec3 target_tcp_wrt_base = point_rig2base(tf,target_tcp_wrt_rig);

    target_tcp_pose[0] = target_tcp_wrt_base.x;
    target_tcp_pose[1] = target_tcp_wrt_base.y;

    bool at_position = true;
    for (u32 i=0; i < 6; i++) {
        if (std::abs(target_tcp_pose[i] - current_tcp_pose[i]) > 5e-3) {
            at_position = false;
            break;
        }
    }

    if(!at_position)
    {
        PathPoint p1 = {&target_tcp_pose[0], PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0}; 
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop) {
            move_path_async(robot_control, control_state, path0);
        }
    
        std::cout << "sending robot to x: " << target_tcp_pose[0] << " y: " << target_tcp_pose[1] << std::endl;
    }
    else
    {
        std::cout << "robot already at target pose" << std::endl;
    }
}

#endif
