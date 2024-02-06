#include "robot_base.h"
#include "robot_primitives.h"

static double above_arena_j[6] = {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617};
static double above_arena_tcp[6] = {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585};

// out of camera 
static double out_of_camera_low_j[6] = {-2.73414117494692, -0.6638696950725098, -2.0104260444641113, -2.061733385125631, 1.5940773487091064, -1.2271245161639612};
static double out_of_camera_low_tcp[6] = {-0.1936711173817483, 0.09753491222739162, 0.45202619507830255, -0.09796980156964033, 3.1100134771883448, -0.01925119606879251};

// for floor ramp
static double above_ramp_high_j[6] = {-3.356523577366964, -1.252788857822754, -2.401075839996338, -1.090951756840088, 1.5763905048370361, -1.8488777319537562};
static double above_ramp_high_tcp[6] = {-0.36829747467523344, 0.25725994087971105, 0.11788926912773004, -0.09791205513363772, 3.10996285969568, -0.019268017557725576};
static double ramp_floor_tcp[3][6] = {
        {-0.3682879396141603, 0.25727281198074253, -0.2559432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05},
        {-0.3682879396141603, 0.25727281198074253, -0.2609432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05},
        {-0.3682879396141603, 0.25727281198074253, -0.2629432346796412, -0.09795307260257677, 3.1400548461526236, 3.9332539017258435e-05}
};

// maybe change z the same to ramp
static double obstacle_floor_tcp[3][6] = {
    {-0.5352516247764988, 0.15409022645278422, -0.2817606385385134, 0.0, 3.1237, 0.0},
    {-0.5352516247764988, 0.15409022645278422, -0.2817606385385134, 0.0, 3.1237, 0.0},
    {-0.5352516247764988, 0.15409022645278422, -0.2817606385385134, 0.0, 3.1237, 0.0}
};

// for ball dispensor
static double ball_tcp[6] = {-0.7815296667776098, 0.41696434802263094, 0.8526616110694687, 0.08484427498306694, -2.817563239109248, -1.3660432991591152};
static double ball_to_dispenser_tcp[6] = {0.0, -0.01206919,  0.05445303, 0.0, 0.0, 0.0};

// todo, make this part of curriculum, recalibrate grimlock 
static double drop_ball_tcp[3][6] = {
    {-0.24649784220928028, -0.6780627286027529, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655},
    {-0.24649784220928028, -0.6780627286027529, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655},
    {0.14012911977911227, -0.5821583612758228, 0.155, 0.00014979447332055936, -3.14157138791493, -0.00012628180956507655}
};

// height difference, deal with it later
static float arena_height= 0.0883;

static f32 robot_speed = 1.1;
static f32 robot_acc = 1.1; 


enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

volatile ArmRobotState g_robot_state[3];
std::mutex g_robot_mutex[3];


void object_initial_tcp(RigidObject* rigid_object)
{
    switch (rigid_object->type) 
    {
        case RAMP_T:
            for (int i=0; i<6; i++) {
                rigid_object->initial_robot_tcp[i] = ramp_floor_tcp[rigid_object->robot_id][i];
            }
            break;
        case CUBE_T:
            for (int i=0; i<6; i++) {
                rigid_object->initial_robot_tcp[i] = obstacle_floor_tcp[rigid_object->robot_id][i];
            }
            break;
        case SPHERE_T:
            for (int i=0; i<6; i++) {
                rigid_object->initial_robot_tcp[i] = ball_tcp[i];
            }
            break;
    }
}


void initialize_scene_objects(RobotRig* robot_rig, int num_ramps, int num_balls, int num_obstcles, mj_context* mj_c)
{
    robot_rig->total_num_objects = num_ramps + num_balls + num_obstcles;

    robot_rig->ramps = (RigidObject *)malloc(sizeof(RigidObject) * num_ramps);
    robot_rig->balls = (RigidObject *)malloc(sizeof(RigidObject) * num_balls);
    robot_rig->obstacles = (RigidObject *)malloc(sizeof(RigidObject) * num_obstcles);

    int ramp_offset = get_object_mj_offset(mj_c, "wedge_jnt_b");
    
    initialize_mujoco_object(&robot_rig->ramps[0], mj_c, 0, ramp_offset, RAMP_T);
    initialize_mujoco_object(&robot_rig->ramps[1], mj_c, 1, ramp_offset, RAMP_T);
    initialize_mujoco_object(&robot_rig->ramps[2], mj_c, 2, ramp_offset, RAMP_T);
    for (int i = 0; i < num_ramps; i++) {
        object_initial_tcp(&robot_rig->ramps[i]);
    }

    int obstacle_offset = ramp_offset + 3 * 7;
    initialize_mujoco_object(&robot_rig->obstacles[0], mj_c, 0, obstacle_offset, CUBE_T);
    initialize_mujoco_object(&robot_rig->obstacles[1], mj_c, 1, obstacle_offset, CUBE_T);
    initialize_mujoco_object(&robot_rig->obstacles[2], mj_c, 2, obstacle_offset, CUBE_T);
    for (int i = 0; i < num_obstcles; i++) {
        object_initial_tcp(&robot_rig->obstacles[i]);
    }
}


void robot_manager(TrialData* trial_data,  Curriculum* exp_curr, RobotRig* robot_rig, ShelterContext* shelter_context, bool* repeat_trial)
{
    trial_data->state = TR_IDLE;
    printf("Trial manager started.\n");

    RigidObject* ramps = robot_rig->ramps;
    RigidObject* balls = robot_rig->balls;
    ThreadMessage action;

    while(trial_data->activate) {
        // std::cout << trial_data->state << std::endl;
        switch (trial_data->state) 
        {
            case TR_START_NEW:
            {
                // send robot conmands
                if (!(*repeat_trial)) {
                    if (trial_data->which_trial < exp_curr->num_trials-1) {
                        trial_data->which_trial++;
                    } else {
                        trial_data->which_trial = 0;
                    }
                }
             
                Trial* trial = &exp_curr->trials[trial_data->which_trial];

                // for (int i = 0; i < 3; i++) {
                //     if (*repeat_trial) {
                //         if (i == trial->robot_id) {
                //             const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                //             action = {GrabBall, NULL};
                //             robot_rig->robots[i].queue->push(action);
                            
                //             action = {PlaceBallRamp, NULL};
                //             robot_rig->robots[i].queue->push(action);
                //             g_robot_state[i] = RobotBusy;
                //         }
                //     } else {
                //         if (i == trial->robot_id) {
                //             // for each robot, determine what to do 
                //             switch (trial->object_type) {
                //                 case RAMP_T:
                //                     RigidObject* target_object = &robot_rig->ramps[trial->object_idx];
                //                     set_robot_ramp_tcp(trial->object_xyz, trial->object_rz, &robot_rig->robots[i], &target_object->robot_tcp);
                //                     set_ramp_ball_drop_tcp(trial->drop_height, trial->object_xyz, trial->object_rz, &robot_rig->robots[i], &balls[i].robot_tcp, target_object->robot_tcp.rz); 
                //                     if (target_object->state == OnFloor) {
                //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                //                         action = {GrabObjectFloor, &ramps[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {PlaceObjectAt, &ramps[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {GrabBall, &balls[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {PlaceBallRamp, &balls[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         g_robot_state[i] = RobotBusy;
                //                     } else  {
                //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                //                         action = {ReplaceObject, &ramps[i]};
                //                         robot_rig->robots[i].queue->push(action);

                //                         action = {GrabBall, NULL};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {PlaceBallRamp, &balls[i]};
                //                         robot_rig->robots[i].queue->push(action);

                //                         g_robot_state[i] = RobotBusy;
                //                     }
                //                     break;
                //                 case CUBE_T:
                //                     RigidObject* target_object = &robot_rig->obstacles[trial->object_idx];
                //                     set_robot_obstacle_tcp(trial->object_xyz, trial->object_rz, &robot_rig->robots[i], &target_object->robot_tcp);
                //                     if (target_object->state == OnFloor) {
                //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                //                         action = {GrabObjectFloor, &ramps[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {PlaceObjectAt, &ramps[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {GrabBall, &balls[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         action = {PlaceBallRamp, &balls[i]};
                //                         robot_rig->robots[i].queue->push(action);
                                        
                //                         g_robot_state[i] = RobotBusy;
                //                     }
                //                     break;
                //             }

                //         } else {
                            

                //             if (ramps[i].state == OnArena) {
                //                 const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                //                 action = {PutObjectFloor, &ramps[i]};
                //                 robot_rig->robots[i].queue->push(action);
                //                 g_robot_state[i] = RobotBusy;
                //             }
                //         }


                //     }
                // }

                trial_data->state = TR_WAIT_SETUP;
                break;
            }
            case TR_WAIT_SETUP:
            {
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                if (!shelter_context->offline) {
                    ENetPacket *packet = enet_packet_create("Open Door", strlen("Open Door") + 1, ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context->peer, 0, packet);
                }
                
                trial_data->state = TR_WAIT_BALL_TRIGGER;
                break;
            }
            case TR_BALL_DROP:
            {
                Trial* trial = &exp_curr->trials[trial_data->which_trial];
                {
                    const std::lock_guard<std::mutex> lock(g_robot_mutex[trial->robot_id]);
                    action = {DropBall, NULL};
                    robot_rig->robots[trial->robot_id].queue->push(action);
                    g_robot_state[trial->robot_id] = RobotBusy;
                }
                trial_data->state = TR_WAIT_RAT_FETCH_S;
                break;
            }
            case TR_GIVE_BALL:
            {
                Trial* trial = &exp_curr->trials[trial_data->which_trial];
                // get the idle robot to drop a ball
                std::vector<int> idle_robot;
                for (uint i = 0; i<3; i++) {
                    if (i != trial->robot_id) {
                        idle_robot.push_back(i);
                    }
                }
                int select_idx = rand() % 2;
                int which_robot = idle_robot[select_idx];
                {
                    const std::lock_guard<std::mutex> lock(g_robot_mutex[trial->robot_id]);

                    action = {GrabBall, NULL};
                    robot_rig->robots[which_robot].queue->push(action);
                    
                    action = {GiveBall, NULL};
                    robot_rig->robots[which_robot].queue->push(action);

                    action = {DropBall, NULL};
                    robot_rig->robots[which_robot].queue->push(action);
                }
                trial_data->state = TR_WAIT_RAT_FETCH_F;
                break;
            }
            case TR_EXIT: 
            {
                printf("Exit trial manager.\n");
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                for (int i = 0; i < 3; i++) {
                    if (ramps[i].state == OnArena) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } 
                    }
                }
                trial_data->state = TR_IDLE;
                return;
            }
            default:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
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
                case GoHome:
                {
                    go_home(&robot_control, &robot_receive, &robot->control_state, out_of_camera_low_j, robot_speed, robot_acc);
                    break;
                }
                case GrabBall:
                {
                    grab_ball(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j, ball_to_dispenser_tcp, ball_tcp, above_arena_j, robot_speed, robot_acc);
                    break;
                }
                case GiveBall:
                {
                    give_ball(&robot_control, &gripper, &robot->control_state, drop_ball_tcp[robot_idx], robot_speed, robot_acc);
                    break;
                }
                case DropBall:
                {
                    std::vector<double> current_tcp_pos = robot_receive.getActualTCPPose();
                    double current_tcp_array[6];
                    std::copy(current_tcp_pos.begin(), current_tcp_pos.end(), current_tcp_array);
                    drop_ball(&robot_control, &gripper, &robot->control_state, current_tcp_array, above_arena_j, out_of_camera_low_j, robot_speed, robot_acc);
                    break;
                }
                case GrabObjectFloor:
                {
                    grab_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j, above_ramp_high_j, message.object->initial_robot_tcp, above_arena_j, robot_speed, robot_acc);
                    break;
                }
                case PutObjectFloor:
                {
                    pick_up_object(&robot_control, &gripper, &robot->control_state, above_arena_j, message.object->current_robot_tcp, arena_height, robot_speed, robot_acc);
                    put_object_floor(&robot_control, &gripper, &robot->control_state, out_of_camera_low_j, above_ramp_high_j, message.object->initial_robot_tcp, above_arena_j, robot_speed, robot_acc);
                    message.object->state = OnFloor;
                    break;
                }
                case PlaceObjectAt:
                {
                    place_object_at(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j, above_arena_j, above_arena_tcp, arena_height, robot_speed, robot_acc);
                    message.object->state = OnArena;
                    break;
                }
                case PlaceBallRamp:
                {
                    place_ball_ramp(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, above_arena_tcp, robot_speed, robot_acc);
                    break;
                }
                case ReplaceObject:
                {
                    replace_object(&robot_control, &gripper, &robot->control_state, &message.object->robot_tcp, message.object->current_robot_tcp, out_of_camera_low_j, above_arena_j, above_arena_tcp, arena_height, robot_speed, robot_acc);
                    message.object->state = OnArena;
                    break;
                }
                case UpdateObjectTcp:
                {
                    tcp_from(&robot_control, message.object->current_robot_tcp, above_arena_tcp, &message.object->robot_tcp.pos, &message.object->robot_tcp.rz);
                    message.object->current_robot_tcp[2] = arena_height;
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

