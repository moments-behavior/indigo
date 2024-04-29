#include "robot_base.h"
#include "robot_primitives.h"

static double above_arena_j[3][6] = {
    {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617},
    {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617},
    {-1.0112102667437952, -1.495110349064209, -1.6032967567443848, -1.6141745052733363, 1.569483757019043, 0.540283203125}
};


static double above_arena_tcp[3][6] = {
    {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585},
    {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585},
    {0.19431487788642884, -0.6390266469097465, 0.45533948589574746, -0.030508202147143188, 3.1414159982305416, -0.0012269644631056598}
};

// out of camera 
static double out_of_camera_low_j[3][6] = {
    {-2.73414117494692, -0.6638696950725098, -2.0104260444641113, -2.061733385125631, 1.5940773487091064, -1.2271245161639612},
    {-2.73414117494692, -0.6638696950725098, -2.0104260444641113, -2.061733385125631, 1.5940773487091064, -1.2271245161639612},
    {0.8249130249023438, -1.1108501714519043, -1.6137185096740723, -1.9638906917967738, 1.570009708404541, 2.366586685180664}
};

static double out_of_camera_low_tcp[3][6] = {
    {-0.1936711173817483, 0.09753491222739162, 0.45202619507830255, -0.09796980156964033, 3.1100134771883448, -0.01925119606879251},
    {-0.1936711173817483, 0.09753491222739162, 0.45202619507830255, -0.09796980156964033, 3.1100134771883448, -0.01925119606879251},
    {0.379469749431733, 0.1539797550833224, 0.600154296830287, 0.02254512283358855, -3.141462427035972, -2.4231247624046992e-05}
};

// for floor ramp
static double above_ramp_high_j[3][6] = {
    {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562},
    {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562},
    {1.0277619361877441, -1.194913701420166, -2.4435105323791504, -1.0748589795878907, 1.5697107315063477, 2.5836825370788574}
};

static double above_ramp_high_tcp[3][6] = {
    {-0.36829747467523344, 0.25725994087971105, 0.11788926912773004, -0.09791205513363772, 3.10996285969568, -0.019268017557725576},
    {-0.36829747467523344, 0.25725994087971105, 0.11788926912773004, -0.09791205513363772, 3.10996285969568, -0.019268017557725576},
    {0.35469746994773566, 0.24998688839347116, 0.11761422942406555, 0.02254512283358855, -3.141462427035972, -2.4231247624046992e-05}
};

static double ramp_floor_tcp[3][6] = {
        {-0.3682879396141603, 0.25727281198074253, -0.2609432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05},
        {-0.3682879396141603, 0.25727281198074253, -0.2609432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05},
        {0.35468781990908255, 0.2499606976084028, -0.2609432346796412, 0.022597337054882025, -3.1414853295916583, 4.8306406237888484e-05}
};

static double obstacle_floor_tcp[3][6] = {
    {-0.5352458480569273, 0.15410362736535702, -0.287666268734393, 0.0, 3.1415, 0.0},
    {-0.5352458480569273, 0.15410362736535702, -0.287666268734393, 0.0, 3.1415, 0.0},
    {0.5197286180996883, 0.1675652016945653, -0.287666268734393, 0.022545501711570878, -3.141498298763656, 9.413364589376646e-06}
};

// for ball dispensor
static double ball_tcp[6] = {-0.7815296667776098, 0.41696434802263094, 0.8526616110694687, 0.08484427498306694, -2.817563239109248, -1.3660432991591152};
static double ball_to_dispenser_tcp[6] = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

// height difference, deal with it later
// static float arena_height = 0.0883; 

static f32 robot_speed = 1.1;
static f32 robot_acc = 1.1; 


enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

volatile ArmRobotState g_robot_state[3];
std::mutex g_robot_mutex[3];

void initialize_scene_objects(RobotRig* robot_rig, mj_context* mj_c)
{
    robot_rig->ramps = (RigidObject *)malloc(sizeof(RigidObject) * 3);
    robot_rig->obstacles = (RigidObject *)malloc(sizeof(RigidObject) * 3);
    robot_rig->balls = (RigidObject *)malloc(sizeof(RigidObject) * 3);

    int ramp_offset = get_object_mj_offset(mj_c, "wedge_jnt_b");
    initialize_mujoco_object(&robot_rig->ramps[0], mj_c, 0, ramp_offset);
    initialize_mujoco_object(&robot_rig->ramps[1], mj_c, 1, ramp_offset);
    initialize_mujoco_object(&robot_rig->ramps[2], mj_c, 2, ramp_offset);
    for (int i = 0; i < 3; i++) {
        for(int j=0; j<6; j++) {
            robot_rig->ramps[i].initial_robot_tcp[j] = ramp_floor_tcp[i][j];
        }    
    }

    int obstacle_offset = ramp_offset + 3 * 7;
    initialize_mujoco_object(&robot_rig->obstacles[0], mj_c, 0, obstacle_offset);
    initialize_mujoco_object(&robot_rig->obstacles[1], mj_c, 1, obstacle_offset);
    initialize_mujoco_object(&robot_rig->obstacles[2], mj_c, 2, obstacle_offset);
    for (int i = 0; i < 3; i++) {
        for(int j=0; j<6; j++) {
            robot_rig->obstacles[i].initial_robot_tcp[j] = obstacle_floor_tcp[i][j];
        }    
    }

    int ball_offset = ramp_offset + 6 * 7;
    initialize_mujoco_object(&robot_rig->balls[0], mj_c, 0, ball_offset);
    initialize_mujoco_object(&robot_rig->balls[1], mj_c, 1, ball_offset);
    initialize_mujoco_object(&robot_rig->balls[2], mj_c, 2, ball_offset);
    int ball_qv_offset = ramp_offset + 6 * 6;
    initialize_mujoco_ball_qv(&robot_rig->balls[0], mj_c, 0, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[1], mj_c, 1, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[2], mj_c, 2, ball_qv_offset);
}


bool object_moved(ObjectVariables* current_state_v, ObjectVariables* next_state_v) {
    if (is_close(current_state_v->xyz, next_state_v->xyz) && fabs(current_state_v->rz - next_state_v->rz) < 1e-5) {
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
                case GrabBall:
                {
                    grab_ball(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], ball_to_dispenser_tcp, ball_tcp, above_arena_j[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case GiveBall:
                {
                    give_ball(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case DropBall:
                {
                    drop_ball(&robot_control, &gripper, &robot->control_state, message.object->current_robot_tcp, above_arena_j[robot_idx], out_of_camera_low_j[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case GrabObjectFloor:
                {
                    grab_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], above_ramp_high_j[robot_idx], message.object->initial_robot_tcp, above_arena_j[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case PutObjectFloor:
                {
                    pick_up_object(&robot_control, &gripper, &robot->control_state, above_arena_j[robot_idx], message.object->current_robot_tcp, robot_speed, robot_acc);
                    put_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j[robot_idx], above_ramp_high_j[robot_idx], message.object->initial_robot_tcp, above_arena_j[robot_idx], robot_speed, robot_acc);
                    message.object->t_state.state = OFFARENA;
                    break;
                }
                case PlaceObjectAt:
                {
                    place_object_at(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case PlaceObjectAtThenHome:
                {
                    place_object_at_then_home(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case PlaceBallRamp:
                {
                    place_ball_ramp(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case ReplaceObject:
                {
                    replace_object(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc);
                    message.object->t_state.state = ONARENA;
                    break;
                }
                case ReplaceObjectThenHome:
                {
                    replace_object_then_home(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j[robot_idx], above_arena_j[robot_idx], above_arena_tcp[robot_idx], robot_speed, robot_acc);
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

