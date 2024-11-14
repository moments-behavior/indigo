#include "robot_base.h"
#include "robot_primitives.h"

static double above_arena_j[3][6] = {
    {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617},
    {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617},
    {1.4221582412719727, -1.7557436428465785, 1.7293441931353968, -1.543560580616333, -1.5725672880755823, -0.12463695207704717}
};

static double above_arena_tcp[3][6] = {
    {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585},
    {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585},
    {0.08642509922164411, -0.5978816895025086, 0.43729396606789384, 0.038926383556010316, 3.141336657155504, -7.49451314241707e-05}
};

// out of camera 
static double out_of_camera_low_j[3][6] = {
    {-2.877000872288839, -1.0456035894206543, -1.4193806648254395, -2.2742496929564417, 1.5902023315429688, -1.3700860182391565},
    {-2.877000872288839, -1.0456035894206543, -1.4193806648254395, -2.2742496929564417, 1.5902023315429688, -1.3700860182391565},
    {3.0593700408935547, -2.023482938806051, 1.4082420508014124, -0.9546969693950196, -1.5727112928973597, 1.4282021522521973}
};

static double out_of_camera_low_tcp[3][6] = {
    {-0.2835806935967743, 0.09602019606172035, 0.7046169271989745, -0.10076759214155168, 3.1090466927736116, -0.021224179398329105},
    {-0.2835806935967743, 0.09602019606172035, 0.7046169271989745, -0.10076759214155168, 3.1090466927736116, -0.021224179398329105},
    {0.331762903779582, 0.14721481223831312, 0.7007530967866835, -0.09476001898846004, 3.140138448283547, 8.677314506336271e-06}
};

// for floor ramp
static double above_ramp_high_j[3][6] = {
    {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562},
    {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562},
    {3.342384099960327, -1.9722796879210414, 2.434404198323385, -2.0323502025999964, -1.578280274068014, 1.7415366172790527}
};

static double ramp_floor_tcp[3][6] = {
    {-0.345101, 0.248432, -0.146675, 0.0, -3.1414, 0.0},
    {-0.345101, 0.248432, -0.146675, 0.0, -3.1414, 0.0},
    {0.345101, 0.248432, -0.146675, 0.0, -3.1414, 0.0}
};

// static double obstacle_floor_tcp[3][6] = {
//     {-0.515058, 0.154103, -0.169675, 0.0, -3.1414, 0.0},
//     {-0.515058, 0.154103, -0.169675, 0.0, -3.1414, 0.0},
//     {0.515058, 0.154103, -0.169675, 0.0, -3.1414, 0.0}
// };

static double obstacle_floor_tcp[3][6] = {
    {-0.515058, 0.154103, -0.172675, 0.0, -3.1414, 0.0},
    {-0.515058, 0.154103, -0.169675, 0.0, -3.1414, 0.0},
    {0.515058, 0.154103, -0.171675, 0.0, -3.1414, 0.0}
};

static double container_floor_tcp[3][6] = {
    {-0.557919, 0.154103, -0.135675, 0.0, -3.14139, 0.0},
    {-0.557919, 0.154103, -0.135675, 0.0, -3.14139, 0.0},
    {0.557919, 0.154103, -0.135675, 0.0, -3.14139, 0.0}
};

// for ball dispensor 2 per robot
static double ball_tcp_close[3][6] = {
    {-0.7815296667776098, 0.41696434802263094, 0.8526616110694687, 0.08484427498306694, -2.817563239109248, -1.3660432991591152},
    {-0.7815296667776098, 0.41696434802263094, 0.8526616110694687, 0.08484427498306694, -2.817563239109248, -1.3660432991591152},
    {0.7847362399804679, 0.41864072833022864, 0.8416789280079545, -0.16573968308184533, -2.659190956513832, -1.5822948118816873},
};

static double ball_tcp_far[3][6] = {
    {-0.9015531634127891, 0.41809728339705354, 0.8480211399385315, 0.417727205280011, -2.5547709216329335, -1.6809901004571195},
    {-0.9015531634127891, 0.41809728339705354, 0.8480211399385315, 0.417727205280011, -2.5547709216329335, -1.6809901004571195},
    {0.9093177003857447, 0.424352376278483, 0.8368721006323284, 0.1290147638853094, 2.5648629939025684, 1.6965323540270187}
};

static double empty_container_0_j[3][6] = {
    {-0.430937, -1.40881, -1.68048, -1.62535, 1.56987, 0.0731649},
    {-0.430937, -1.40881, -1.68048, -1.62535, 1.56987, 0.0731649},
    {-0.430937, -1.40881, -1.68048, -1.62535, 1.56987, 0.0731649}
};

static double empty_container_1_tcp[3][6] = {
    {0.562837, -0.101776, 0.757065, 0.342621, 0.137841, 2.04318},
    {0.562837, -0.101776, 0.757065, 0.342621, 0.137841, 2.04318},
    {0.562837, -0.101776, 0.757065, 0.342621, 0.137841, 2.04318}
};


static double ball_to_dispenser_tcp[6] = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

static f32 robot_speed = 1.2;
static f32 robot_acc = 1.2; 

enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

volatile ArmRobotState g_robot_state[3];
std::mutex g_robot_mutex[3];

void initialize_scene_objects(RobotRig* robot_rig, mj_context* mj_c)
{
    int ramp_offset = get_object_mj_offset(mj_c, "wedge_jnt_b");
    initialize_mujoco_object(&robot_rig->ramps[0], mj_c, 0, ramp_offset, false);
    initialize_mujoco_object(&robot_rig->ramps[1], mj_c, 1, ramp_offset, false);
    initialize_mujoco_object(&robot_rig->ramps[2], mj_c, 2, ramp_offset, false);
    for (int i = 0; i < 3; i++) {
        for(int j=0; j<6; j++) {
            robot_rig->ramps[i].initial_robot_tcp[j] = ramp_floor_tcp[i][j];
        }
        robot_rig->ramps[i].gripper_grab_width = 140;
    }

    int obstacle_offset = ramp_offset + 3 * 7;
    initialize_mujoco_object(&robot_rig->obstacles[0], mj_c, 0, obstacle_offset, false);
    initialize_mujoco_object(&robot_rig->obstacles[1], mj_c, 1, obstacle_offset, false);
    initialize_mujoco_object(&robot_rig->obstacles[2], mj_c, 2, obstacle_offset, false);
    for (int i = 0; i < 3; i++) {
        for(int j=0; j<6; j++) {
            robot_rig->obstacles[i].initial_robot_tcp[j] = obstacle_floor_tcp[i][j];
        }
        robot_rig->obstacles[i].gripper_grab_width = 140;
    }

    // seperate mujoco intialization and robot 
    for (int i = 0; i < 3; i++) {
        for(int j=0; j<6; j++) {
            robot_rig->containers[i].initial_robot_tcp[j] = container_floor_tcp[i][j];
        }
        robot_rig->containers[i].gripper_grab_width = 50;
    }

    int ball_offset = ramp_offset + 6 * 7;
    initialize_mujoco_object(&robot_rig->balls[0], mj_c, 0, ball_offset, false);
    initialize_mujoco_object(&robot_rig->balls[1], mj_c, 1, ball_offset, false);
    initialize_mujoco_object(&robot_rig->balls[2], mj_c, 2, ball_offset, false);
    int ball_qv_offset = ramp_offset + 6 * 6;
    initialize_mujoco_ball_qv(&robot_rig->balls[0], mj_c, 0, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[1], mj_c, 1, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[2], mj_c, 2, ball_qv_offset);
    for (int i=0; i < 3; i++) {
        robot_rig->ball_counter[i] = 0;
    }

    int give_ball_offset = ramp_offset + 9 * 7;
    initialize_mujoco_object(&robot_rig->give_balls[0], mj_c, 0, give_ball_offset, false);
    initialize_mujoco_object(&robot_rig->give_balls[1], mj_c, 1, give_ball_offset, false);
    initialize_mujoco_object(&robot_rig->give_balls[2], mj_c, 2, give_ball_offset, false);
    int give_ball_qv_offset = ramp_offset + 9 * 6;
    initialize_mujoco_ball_qv(&robot_rig->give_balls[0], mj_c, 0, give_ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->give_balls[1], mj_c, 1, give_ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->give_balls[2], mj_c, 2, give_ball_qv_offset);

    int movable_cute_offset = get_object_mj_offset(mj_c, "movable_box");
    int qpos_offset = (movable_cute_offset - ramp_offset) * 7 + ramp_offset;
    initialize_mujoco_object(&robot_rig->movable_cube, mj_c, 0, qpos_offset, false);

    robot_rig->movable_cube.robot_tcp_curr = new RobotTCP;
    robot_rig->movable_cube.gripper_grab_width = 140;
}


bool object_moved(ObjectVariables* current_state_v, ObjectVariables* next_state_v, f32 thresh, f32 rz_thresh) {
    if (is_close(current_state_v->xyz, next_state_v->xyz, thresh) && fabs(current_state_v->rz - next_state_v->rz) < rz_thresh) {
        return false;
    } else {
        return true;
    }
}

void robot_work(RobotRig* robot_rig, int robot_idx, double* joint_position, double* gripper_velocity) 
{   
    RobotData* robot = &robot_rig->robots[robot_idx];
    
    const char* work_ip;
    if (robot->control_state.offline_mode) {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }

    RTDEControlInterface robot_control(work_ip);
    RTDEReceiveInterface robot_receive(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6], gripper_velocity, robot->control_state.offline_mode);
    std::thread virtual_robot_thread = std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper, joint_position, robot);

    while (robot->control_state.activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        while (!robot->queue->empty()) {
            {
                const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
                g_robot_state[robot_idx] = RobotBusy;
            }            
            ThreadMessage message = robot->queue->pop();
            switch (message.action) {
                case OpenGripper:
                {
                    gripper.move(140);
                    break;
                }
                case CloseGripper:
                {
                    gripper.close();
                    break;
                }
                case StopJ:
                {
                    robot_control.stopJ(1.0);
                    break;
                }
                case GoAboveArena:
                    go_above_arena(&robot_control, &robot_receive, &robot->control_state, above_arena_j[robot_idx], robot_speed, robot_acc);
                    break;
                case GoHome:
                {
                    go_home(&robot_control, &robot_receive, &robot->control_state, out_of_camera_low_j[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case EmptyContainer:
                {
                    pick_up_object(&robot_control, &gripper, &robot->control_state, above_arena_j[robot_idx], message.object->current_robot_tcp, robot_speed, robot_acc, message.object->gripper_grab_width);
                    empty_container(&robot_control, &gripper, &robot->control_state, message.object->current_robot_tcp, above_arena_j[robot_idx], empty_container_0_j[robot_idx], empty_container_1_tcp[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    break;
                }
                case GrabBall:
                {
                    if (robot_rig->ball_counter[robot_idx] < 25) {
                        grab_ball(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], ball_to_dispenser_tcp, ball_tcp_close[robot_idx], above_arena_j[robot_idx], robot_speed, robot_acc);
                    } else {
                        grab_ball(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], ball_to_dispenser_tcp, ball_tcp_far[robot_idx], above_arena_j[robot_idx], robot_speed, robot_acc);
                    }
                    robot_rig->ball_counter[robot_idx]++;
                    break;
                }
                case GiveBall:
                {
                    give_ball(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case GiveBallFlat:
                {
                    give_ball_flat(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case DropBall:
                {
                    drop_ball(&robot_control, &gripper, &robot->control_state, message.object->current_robot_tcp, above_arena_j[robot_idx], out_of_camera_low_j[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case GrabObjectFloor:
                {
                    grab_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], above_ramp_high_j[robot_idx], message.object->initial_robot_tcp, above_arena_j[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    break;
                }
                case PutObjectFloor:
                {
                    pick_up_object(&robot_control, &gripper, &robot->control_state, above_arena_j[robot_idx], message.object->current_robot_tcp, robot_speed, robot_acc, message.object->gripper_grab_width);
                    put_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], above_ramp_high_j[robot_idx], message.object->initial_robot_tcp, above_arena_j[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = OFFARENA;
                    break;
                }
                case PlaceObjectAt:
                {
                    place_object_at(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case PlaceObjectAtThenHome:
                {
                    place_object_at_then_home(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case PlaceBallOn:
                {
                    place_ball_on(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case ReplaceObject:
                {
                    replace_object(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case ReplaceObjectVision:
                {
                    replace_object_vision(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->robot_tcp_curr, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break; 
                }
                case ReplaceObjectVisionThenHome:
                {
                    replace_object_vision_then_home(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->robot_tcp_curr, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break; 
                }
                case ReplaceObjectThenHome:
                {
                    replace_object_then_home(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], robot_speed, robot_acc, message.object->gripper_grab_width);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case UpdateObjectTcp:
                {
                    tcp_from(&robot_control, message.object->current_robot_tcp, above_arena_tcp[robot_idx], &message.object->robot_tcp.pos, &message.object->robot_tcp.rz);
                    break;
                }
                case GetPose:
                {
                    get_pose(&robot_receive, robot->rotation_matrix, robot->tvec);
                    break;
                }   
            }
        }

        {
            const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
            g_robot_state[robot_idx] = RobotIdle;
        }
    }
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}

