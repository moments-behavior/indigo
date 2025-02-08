#ifndef ROBOTPRIMITIVES
#define ROBOTPRIMITIVES

#include "robot_control.h"
#include "robot_gripper.h"
#include "robot_base.h"
#include "global.h"

void tcp_from(RTDEControlInterface *robot_control, double *to_tcp, double *from_tcp, vec3 *xyz, f32 *rz, bool skip_z = false)
{
    memcpy(to_tcp, from_tcp, 6 * sizeof(double));
    to_tcp[0] = xyz->x;
    to_tcp[1] = xyz->y;
    if (!skip_z)
    {
        to_tcp[2] = xyz->z;
    }

    std::vector<double> to_tcp_vector(to_tcp, to_tcp + 6);

    std::vector<double> relative_p = {0.0, 0.0, 0.0, 0.0, 0.0, *rz};
    to_tcp_vector = robot_control->poseTrans(to_tcp_vector, relative_p);

    for (int i = 0; i < 6; i++)
    {
        to_tcp[i] = to_tcp_vector[i];
    }
}

void sync_virtual_robot_thread(RTDEReceiveInterface *robot_receive, RobotGripper *robot_gripper, double *joint_position, RobotData *robot)
{
    while (robot->control_state.activate)
    {
        if (robot->sync_virtual_robot)
        {
            std::vector<double> current_pos = robot_receive->getActualQ();
            for (int i = 0; i < current_pos.size(); i++)
            {
                joint_position[i] = current_pos[i];
            }

            if (!robot->control_state.offline_mode)
            {
                joint_position[6] = robot_gripper->get_position_from_robot();
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void grab_board(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
               double *out_of_camera_j_low, f32 robot_speed, f32 robot_acc)
{
    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }
    PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    double grab_board_j[6] = {-2.217353169118063, -1.8389040432372035, -1.4014010429382324, -2.886891027490133, -0.30264360109438115, -3.2656615416156214};
    PathPoint p2 = {grab_board_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }
}

void board_movement(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state, f32 robot_speed, f32 robot_acc) {
    double robot_stop_locations_j[25][6] = {{-2.0102761427508753, -1.8778826198973597, -1.937817096710205, -2.982448240319723, -0.26534778276552373, -2.046126667653219},
{-1.5784314314471644, -1.9587236843504847, -2.2194180488586426, -4.314352413217062, -0.24503928819765264, -0.3367961088763636},
{-1.6129382292376917, -1.4106405538371583, -2.406623363494873, -3.0386516056456507, -0.3667486349688929, -2.018383328114645},
{-1.615960423146383, -1.791802545587057, -2.0093350410461426, -3.0509172878661097, -0.3694422880755823, -2.022623840962545},
{-1.6103842894183558, -1.8922697506346644, -1.8070292472839355, -3.363002916375631, -0.35960656801332647, -2.033668343220846},
{-1.8670170942889612, -2.201627393762106, -1.3220982551574707, -3.3730207882323207, -0.5805757681476038, -2.2714956442462366},
{-2.387517754231588, -1.8974930248656214, -1.9567646980285645, -2.619375844995016, -1.8456428686725062, -3.5067082087146204},
{-2.008442227040426, -1.9970470867552699, -1.8089566230773926, -2.6549583874144496, -1.1918614546405237, -3.405918900166647},
{-2.3761687914477747, -1.793497224847311, -2.2634005546569824, -2.2001739941039027, -1.837069336568014, -3.587992016469137},
{-1.5465453306781214, -1.3480051320842286, -2.671008586883545, -2.2983585796751917, -1.1427210013019007, -3.5107396284686487},
{-2.222041908894674, -1.653151651422018, -2.4026780128479004, -2.272294660607809, -2.408372942601339, -3.558375660573141},
{-1.0918009916888636, -1.6768623791136683, -2.4207777976989746, -2.7037607632079066, -0.06404239336122686, -3.0082817713366907},
{-1.4410508314715784, -1.809601446191305, -2.224989414215088, -2.54746212581777, -0.08345061937441045, -3.2989590803729456},
{-1.4936202208148401, -2.205254217187399, -1.574023723602295, -2.690327306787008, -0.13467294374574834, -3.411999289189474},
{-2.227596108113424, -2.532795568505758, -0.6158690452575684, -3.2163788280882777, -0.8705046812640589, -3.807800833378927},
{-1.3738215605365198, -1.9351221523680628, -1.882051944732666, -2.6167904339232386, -0.21584588686098272, -3.601974074040548},
{-1.5068514982806605, -1.8726116619505824, -2.1084017753601074, -2.293100496331686, -1.5601752440081995, -3.3517959753619593},
{-0.2594354788409632, -1.8055745563902796, -2.279623508453369, -1.9616309605040492, -0.31408435503114873, -3.409996573125021},
{-0.7639134565936487, -1.3964455884746094, -2.4218058586120605, -2.398482461968893, -1.9556768576251429, -3.2101147810565394},
{-1.0817974249469202, -1.8976732693114222, -1.7351059913635254, -3.5683299503722132, -2.8244012037860315, -4.398813788090841},
{-0.6224606672870081, -2.0718285046019496, -1.906644344329834, -2.261862417260641, -2.2597816626178187, -3.240100685750143},
{-0.6483319441424769, -1.7293936214842738, -2.4602456092834473, -2.0332237682738246, -2.4890554586993616, -3.165506426488058},
{-1.1191003958331507, -2.0620199642577113, -1.789625644683838, -2.30374874691152, -2.463212792073385, -2.799891535435812},
{-1.1352618376361292, -2.428666730920309, -1.1569876670837402, -2.586233755151266, -1.7096360365497034, -2.8356898466693323},
{-1.7907021681415003, -2.2968317470946253, -1.405045509338379, -2.4234043560423792, -2.3596814314471644, -2.7391660849200647}};

    for (auto & loc_i : robot_stop_locations_j) {
        PathPoint p1 = {loc_i, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);
        if (!control_state->stop)
        {
            move_path_async(robot_control, control_state, path0);
        }
        calib_state = CalibPoseReached;
        while (calib_state!=CalibNextPose) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}


void grab_ball(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
               double *out_of_camera_j_low, double *ball_to_dispenser_tcp, double *ball_tcp, double *above_arena_j,
               f32 robot_speed, f32 robot_acc)
{
    
    double dispenser_tcp[6];
    for (u32 i = 0; i < 6; i++)
    {
        dispenser_tcp[i] = ball_tcp[i] + ball_to_dispenser_tcp[i];
    }

    PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {dispenser_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {ball_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop)
    {
        gripper->close_async(control_state);
    }

    PathPoint p4 = {dispenser_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}

void go_above_arena(RTDEControlInterface *robot_control, RTDEReceiveInterface *robot_receive, ControlState *control_state,
             double *above_arena_j, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i = 0; i < 6; i++)
    {
        if (std::abs(actual_joint_q[i] - above_arena_j[i]) > 10e-3)
        {
            at_position = false;
            break;
        }
    }

    if (!at_position)
    {
        PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop)
        {
            move_path_async(robot_control, control_state, path0);
        }
    }
}


void go_home(RTDEControlInterface *robot_control, RTDEReceiveInterface *robot_receive, ControlState *control_state,
             double *out_of_camera_j_low, f32 robot_speed, f32 robot_acc)
{
    // check if robots is near home
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    bool at_position = true;
    for (u32 i = 0; i < 6; i++)
    {
        if (std::abs(actual_joint_q[i] - out_of_camera_j_low[i]) > 10e-3)
        {
            at_position = false;
            break;
        }
    }

    if (!at_position)
    {
        PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
        std::vector<PathPoint> path0_pts = {p1};
        Path path0 = create_a_path(path0_pts);

        if (!control_state->stop)
        {
            move_path_async(robot_control, control_state, path0);
        }
    }
}

void give_ball(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state, 
        RobotTCP *robot_tcp,  double *current_object_tcp, double *above_arena_tcp, f32 robot_speed, f32 robot_acc)
{

    memcpy(current_object_tcp, above_arena_tcp, 6 * sizeof(double));
    current_object_tcp[0] = robot_tcp->pos.x;
    current_object_tcp[1] = robot_tcp->pos.y;
    current_object_tcp[2] = robot_tcp->pos.z;
    // std::cout << current_object_tcp[2] << std::endl;

    double drop_ball_tcp_up[6];
    memcpy(drop_ball_tcp_up, current_object_tcp, sizeof(drop_ball_tcp_up));
    drop_ball_tcp_up[2] += 0.1;

    PathPoint p1 = {drop_ball_tcp_up, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p2 = {current_object_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }
}

void drop_ball(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state, double *current_tcp, double *above_arena_j, double *out_of_camera_j_low, f32 robot_speed, f32 robot_acc)
{
    double drop_ball_tcp_up[6];
    memcpy(drop_ball_tcp_up, current_tcp, sizeof(drop_ball_tcp_up));
    drop_ball_tcp_up[2] = drop_ball_tcp_up[2] + 0.1;

    PathPoint p1 = {drop_ball_tcp_up, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p2 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p3 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }
}

void grab_object_floor(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                       double *out_of_camera_j_low, double *above_ramp_high_j, double *object_floor_tcp, double *above_arena_j,
                       f32 robot_speed, f32 robot_acc)
{
    double above_ramp_tcp[6];
    memcpy(above_ramp_tcp, object_floor_tcp, sizeof(above_ramp_tcp));
    above_ramp_tcp[2] += 0.1;

    PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    // PathPoint p2 = {above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p3 = {above_ramp_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p4 = {object_floor_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop)
    {
        gripper->close_async(control_state);
    }

    PathPoint p5 = {above_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p6 = {above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p7 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p5, p6, p7};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}

void put_object_floor(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                      double *out_of_camera_j_low, double *above_ramp_high_j, double *ramp_floor_tcp, double *above_arena_j,
                      f32 robot_speed, f32 robot_acc)
{
    double above_ramp_tcp[6];
    memcpy(above_ramp_tcp, ramp_floor_tcp, sizeof(above_ramp_tcp));
    above_ramp_tcp[2] += 0.1;

    PathPoint p1 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    // PathPoint p2 = {above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p3 = {above_ramp_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p4 = {ramp_floor_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p3, p4};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    PathPoint p5 = {above_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p6 = {above_ramp_high_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p7 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p5, p6, p7};
    Path path1 = create_a_path(path1_pts);
    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}

void pick_up_object(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                    double *above_arena_j, double *current_ramp_tcp, f32 robot_speed, f32 robot_acc)
{
    // grab ramp from old location
    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {pick_tcp2, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop)
    {
        gripper->close_async(control_state);
    }

    PathPoint p4 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);
    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}

void place_object_at(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                     RobotTCP *robot_tcp, double *current_ramp_tcp, double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
                     f32 robot_speed, f32 robot_acc)
{
    tcp_from(robot_control, current_ramp_tcp, above_arena_tcp, &robot_tcp->pos, &robot_tcp->rz);

    double pick_tcp[6];
    memcpy(pick_tcp, current_ramp_tcp, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {pick_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {current_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    PathPoint p4 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    // PathPoint p6 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}

void place_object_at_then_home(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                     RobotTCP *robot_tcp, double *current_ramp_tcp, double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
                     f32 robot_speed, f32 robot_acc)
{
    tcp_from(robot_control, current_ramp_tcp, above_arena_tcp, &robot_tcp->pos, &robot_tcp->rz);

    double pick_tcp[6];
    memcpy(pick_tcp, current_ramp_tcp, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {pick_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {current_ramp_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    PathPoint p4 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p6 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }
}


void place_ball_ramp(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                    RobotTCP *robot_tcp, double *drop_ball_tcp, double *above_arena_tcp, f32 robot_speed, f32 robot_acc)
{
    tcp_from(robot_control, drop_ball_tcp, above_arena_tcp, &robot_tcp->pos, &robot_tcp->rz);

    double above_drop_ball_tcp[6];
    memcpy(above_drop_ball_tcp, drop_ball_tcp, 6 * sizeof(double));
    above_drop_ball_tcp[2] = above_drop_ball_tcp[2] + 0.15;

    PathPoint p1 = {above_drop_ball_tcp, PathEntry::MoveJ, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p2 = {drop_ball_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, 0.7, 0.7, 0};

    std::vector<PathPoint> path0_pts = {p1, p2};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }
}

void replace_object(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                    RobotTCP *robot_tcp, double *current_ramp_tcp, double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
                    f32 robot_speed, f32 robot_acc)
{

    // grab ramp from old location
    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {pick_tcp2, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop)
    {
        gripper->close_async(control_state);
    }

    // put ramp in new location
    double pick_tcp_path_zero_orien[6];
    pick_tcp_path_zero_orien[0] = pick_tcp2[0];
    pick_tcp_path_zero_orien[1] = pick_tcp2[1];
    pick_tcp_path_zero_orien[2] = pick_tcp2[2] + 0.08;
    pick_tcp_path_zero_orien[3] = 0;
    pick_tcp_path_zero_orien[4] = -3.1415415898433214;
    pick_tcp_path_zero_orien[5] = 0;

    // new location
    double place_tcp2[6];
    tcp_from(robot_control, place_tcp2, pick_tcp_path_zero_orien, &robot_tcp->pos, &robot_tcp->rz);
    memcpy(current_ramp_tcp, place_tcp2, 6 * sizeof(double));

    double place_tcp[6];
    memcpy(place_tcp, place_tcp2, 6 * sizeof(double));
    place_tcp[2] = pick_tcp_path_zero_orien[2];

    PathPoint p4 = {pick_tcp_path_zero_orien, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {place_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p6 = {place_tcp2, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    // get out of the way
    PathPoint p7 = {place_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p8 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    // PathPoint p9 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path2_pts = {p7, p8};
    Path path2 = create_a_path(path2_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path2);
    }
}


void replace_object_then_home(RTDEControlInterface *robot_control, RobotGripper *gripper, ControlState *control_state,
                    RobotTCP *robot_tcp, double *current_ramp_tcp, double *out_of_camera_j_low, double *above_arena_j, double *above_arena_tcp,
                    f32 robot_speed, f32 robot_acc)
{

    // grab ramp from old location
    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    double pick_tcp2[6];
    memcpy(pick_tcp2, current_ramp_tcp, 6 * sizeof(double));

    double pick_tcp[6];
    memcpy(pick_tcp, pick_tcp2, 6 * sizeof(double));
    pick_tcp[2] += 0.15;

    PathPoint p1 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p2 = {pick_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p3 = {pick_tcp2, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path0_pts = {p1, p2, p3};
    Path path0 = create_a_path(path0_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path0);
    }

    // grabbing
    if (!control_state->stop)
    {
        gripper->close_async(control_state);
    }

    // put ramp in new location
    double pick_tcp_path_zero_orien[6];
    pick_tcp_path_zero_orien[0] = pick_tcp2[0];
    pick_tcp_path_zero_orien[1] = pick_tcp2[1];
    pick_tcp_path_zero_orien[2] = pick_tcp2[2] + 0.08;
    pick_tcp_path_zero_orien[3] = 0;
    pick_tcp_path_zero_orien[4] = -3.1415415898433214;
    pick_tcp_path_zero_orien[5] = 0;

    // new location
    double place_tcp2[6];
    tcp_from(robot_control, place_tcp2, pick_tcp_path_zero_orien, &robot_tcp->pos, &robot_tcp->rz);
    memcpy(current_ramp_tcp, place_tcp2, 6 * sizeof(double));

    double place_tcp[6];
    memcpy(place_tcp, place_tcp2, 6 * sizeof(double));
    place_tcp[2] = pick_tcp_path_zero_orien[2];

    PathPoint p4 = {pick_tcp_path_zero_orien, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p5 = {place_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p6 = {place_tcp2, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path1_pts = {p4, p5, p6};
    Path path1 = create_a_path(path1_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path1);
    }

    if (!control_state->stop)
    {
        gripper->open_sync(control_state, 140);
    }

    // get out of the way
    PathPoint p7 = {place_tcp, PathEntry::MoveL, PathEntry::PositionTcpPose, robot_speed, robot_acc, 0};
    PathPoint p8 = {above_arena_j, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};
    PathPoint p9 = {out_of_camera_j_low, PathEntry::MoveJ, PathEntry::PositionJoints, robot_speed, robot_acc, 0};

    std::vector<PathPoint> path2_pts = {p7, p8, p9};
    Path path2 = create_a_path(path2_pts);

    if (!control_state->stop)
    {
        move_path_async(robot_control, control_state, path2);
    }
}

void get_pose(RTDEReceiveInterface *robot_receive, mat3 rotation_matrix, vec3 tvec)
{
    std::vector<double> actual_tcp_pose = robot_receive->getActualTCPPose();
    std::vector<double> actual_joint_q = robot_receive->getActualQ();
    std::cout << "actual_tcp_pose: " << std::endl;
    for (int i = 0; i < actual_tcp_pose.size(); i++)
        std::cout << actual_tcp_pose.at(i) << ' ';
    std::cout << std::endl;

    std::cout << "actual_joint_q: " << std::endl;
    for (int i = 0; i < actual_joint_q.size(); i++)
        std::cout << actual_joint_q.at(i) << ' ';
    std::cout << std::endl;

    vec3 tcp_pos = {(float)actual_tcp_pose[0] * 1000.0f, (float) actual_tcp_pose[1] * 1000.0f, (float) actual_tcp_pose[2] * 1000.0f};
    vec3 rig_tcp_pos = inverse_coordinate_transfer(rotation_matrix, tvec, tcp_pos);
    printf("rig space: ");
    print_vec(rig_tcp_pos);
    printf("\n");

    vec3 mujoco_tcp_pos = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, rig_tcp_pos);
    printf("mujoco space: ");
    print_vec(mujoco_tcp_pos);
    printf("\n");
}

#endif
