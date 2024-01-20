#include "robot_primitives.h"
#include "robot_base.h"

static double above_arena_j[6] = {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617};
static double above_arena_tcp[6] = {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585};

// touch training
static double full_zero_j[6]    = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
// // for touch training
// static double home_j[6]         = {-0.857821,-2.03225,1.74297,0.283105,1.03865,0.00598302};
// static double table_mid_j[6]    = {1.04454,-2.03225,1.74297,0.283105,1.03865,0.00598302};        
// static double doorstep_j[6]     = {2.29238,-1.6347,1.45922,0.174618,2.28659,0.00283544};
// for pick and place
static double home_j[6] = {0,-1.5708,1.5708,-1.5708,-1.5708,1.5708};
static double table_mid_j[6]    = {1.04454,-1.5708,1.5708,-1.5708,-1.5708,1.5708};        
static double doorstep_j[6]     = {2.29238,-1.5708,1.5708,-1.5708,-1.5708,1.5708};        
static double neutral_j[6]      = {1.57080, -1.83260, 1.83260, -1.57080, -1.57080, 0.00000};
static double folded_j[6]       = {1.57080, -2.09440, 2.49582, -5.58505, -1.57080, 0.00000};
static double pick_top_j[6]     = {-2.21517, -2.40978, 2.41833, -1.57656, -1.56818, -0.64699};
static double delta_z           = 0.02; 
static double delta_jog_tcp_pos         = 0.002;
static double delta_jog_tcp_rot         = 0.02;
static double delta_jog_joint           = 0.02;

static f32 robot_speed = 1.1;
static f32 robot_acc = 1.1; 


enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

volatile ArmRobotState g_robot_state[3];
std::mutex g_robot_mutex[3];

// high-levl thread that manages a state machine that reacts to experiment state and composes primitives
void robot_manager(TrialData* trial_data,  Curriculum* exp_curr, RobotRig* robot_rig, RobotTCP* robot_tcp, Ball* balls )
{
    // trial_data->state = TR_IDLE;
    printf("Trial manager started.\n");

    while(trial_data->activate) {
        std::cout << trial_data->state << std::endl;
        // switch (trial_data->state) 
        // {
        //     case TR_START_NEW:
        //     {
        //         // send robot conmands
        //         if (trial_data->which_trial < exp_curr->num_trials-1) {
        //             trial_data->which_trial++;
        //         } else {
        //             trial_data->which_trial = 0;
        //         }

        //         Trial* trial = &exp_curr->trials[trial_data->which_trial];

        //         for (int i = 0; i < 3; i++) {
        //             if (i == trial->robot_id) {
        //                 // ramps should be on the arena
        //                 if (ramps[i].state == OnFloor) {
        //                     set_robot_ramp_tcp(trial->ramp_xyz, trial->ramp_rz, &robot_rig->robots[i], &robot_tcp[i]);
        //                     set_ramp_ball_drop_tcp(-74.5, trial->ramp_xyz, trial->ramp_rz, &robot_rig->robots[i], &robot_tcp[i]); 
        //                     {
        //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
        //                         robot_rig->robots[i].queue->push(GrabRampFloor);
        //                         robot_rig->robots[i].queue->push(PlaceRampAt);
        //                         robot_rig->robots[i].queue->push(GrabBall);
        //                         robot_rig->robots[i].queue->push(PlaceBallRamp);
        //                         g_robot_state[i] = RobotBusy;
        //                     }
        //                 } else {
        //                     set_robot_ramp_tcp(trial->ramp_xyz, trial->ramp_rz, &robot_rig->robots[i], &robot_tcp[i]);
        //                     set_ramp_ball_drop_tcp(-74.5, trial->ramp_xyz, trial->ramp_rz, &robot_rig->robots[i], &robot_tcp[i]); 
        //                     {
        //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
        //                         robot_rig->robots[i].queue->push(ReplaceObject);
        //                         robot_rig->robots[i].queue->push(GrabBall);
        //                         robot_rig->robots[i].queue->push(PlaceBallRamp);
        //                         g_robot_state[i] = RobotBusy;
        //                     }                            
        //                 }
        //             } else {
        //                 if (ramps[i].state == OnArena) {
        //                     {
        //                         const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
        //                         robot_rig->robots[i].queue->push(PutRampFloor);
        //                         g_robot_state[i] = RobotBusy;
        //                     }
        //                 }
        //             }
        //         }
        //         trial_data->state = TR_WAIT_SETUP;
        //         break;
        //     }
        //     case TR_WAIT_SETUP:
        //     {
        //         for (int i=0; i<3; i++) {
        //             while(g_robot_state[i] != RobotIdle) {
        //                 std::this_thread::sleep_for(std::chrono::milliseconds(1));
        //             }
        //         }
        //         // // open door 
        //         // {
        //         //     ENetPacket *packet = enet_packet_create("Open Door", strlen("Open Door") + 1, ENET_PACKET_FLAG_RELIABLE);
        //         //     enet_peer_send(shelter_context->peer, 0, packet);
        //         // }clear
                
        //         trial_data->state = TR_WAIT_BALL_TRIGGER;
        //         break;
        //     }
        //     case TR_BALL_DROP:
        //     {
        //         Trial* trial = &exp_curr->trials[trial_data->which_trial];
        //         {
        //             const std::lock_guard<std::mutex> lock(g_robot_mutex[trial->robot_id]);
        //             robot_rig->robots[trial->robot_id].queue->push(DropBall);
        //             g_robot_state[trial->robot_id] = RobotBusy;
        //         }
        //         trial_data->state = TR_WAIT_RAT_FETCH_S;
        //         break;
        //     }
        //     case TR_GIVE_BALL:
        //     {
        //         Trial* trial = &exp_curr->trials[trial_data->which_trial];
        //         // get the idle robot to drop a ball
        //         std::vector<int> idle_robot;
        //         for (uint i = 0; i<3; i++) {
        //             if (i != trial->robot_id) {
        //                 idle_robot.push_back(i);
        //             }
        //         }
        //         int select_idx = rand() % 2;
        //         int which_robot = idle_robot[select_idx];
        //         {
        //             const std::lock_guard<std::mutex> lock(g_robot_mutex[trial->robot_id]);
        //             robot_rig->robots[which_robot].queue->push(GrabBall);
        //             robot_rig->robots[which_robot].queue->push(GiveBall);
        //             robot_rig->robots[which_robot].queue->push(DropBall);
        //         }
        //         trial_data->state = TR_WAIT_RAT_FETCH_F;
        //         break;
        //     }
        //     case TR_EXIT: 
        //     {
        //         printf("Exit trial manager.\n");
        //         for (int i=0; i<3; i++) {
        //             while(g_robot_state[i] != RobotIdle) {
        //                 std::this_thread::sleep_for(std::chrono::milliseconds(1));
        //             }
        //         }
        //         for (int i = 0; i < 3; i++) {
        //             if (ramps[i].state == OnArena) {
        //                 {
        //                     const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
        //                     robot_rig->robots[i].queue->push(PutRampFloor);
        //                     g_robot_state[i] = RobotBusy;
        //                 } 
        //             }
        //         }
        //         trial_data->state = TR_IDLE;
        //         return;
        //     }
        // }
    }
}


// low-level thread that spins up the robot(real/sim) and pushes primitives
// sequence of primitives are composed by the high-level experiment thread (above) based on a state machine defined above
void robot_work(RobotData* robot, int robot_idx, double* joint_position, double* gripper_velocity, Ball (*balls)[2]) 
{   

    const char* work_ip;
    if (robot->control_state.offline_mode) 
    {
        work_ip = robot->offline_ip;
    } else {
        work_ip = robot->ip;
    }

    RTDEControlInterface robot_control(work_ip);
    RTDEReceiveInterface robot_receive(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6], gripper_velocity, robot->control_state.offline_mode);
    
    Ball* ball = &(*balls)[0];

    std::thread virtual_robot_thread = std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper, joint_position, robot);
        
    while (robot->control_state.activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        while (!robot->queue->empty()) {
            {
                const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
                g_robot_state[robot_idx] = RobotBusy;
            }            
            int action = robot->queue->pop();
            switch (action) {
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
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, home_j, robot_speed, robot_acc);
                    break;
                }
                case GoNeutral:
                {
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed, robot_acc);
                    break;
                }
                case GoFold:
                {
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, folded_j, robot_speed, robot_acc);
                    break;
                }
                case GoPickTop:
                {
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, pick_top_j, robot_speed, robot_acc);
                    break;
                }                              
                case GetRobotState:
                {
                    get_robot_state(&robot_receive,robot->name,&robot->transforms);
                    break;
                }                
                case GoPick:
                {
                    go_to_ball(&robot_control, &robot_receive, &robot->control_state, &robot->transforms, &robot->target_robot_pose_info, robot_speed, robot_acc,0);
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    gripper.close_async(&robot->control_state);
                    break;
                }                
                case GoPlace:
                {
                    go_to_ball(&robot_control, &robot_receive, &robot->control_state, &robot->transforms, &robot->target_robot_pose_info, robot_speed, robot_acc,1);
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    gripper.move(140);
                    break;
                }
                case DescendToPick:
                {
                    double target_tcp[6]{0.0}; 
                    for (int i = 0; i < 6; i++)
                    {
                        target_tcp[i] = robot->current_robot_pose_info.tcp_wrt_base[i];
                    }
                    
                    target_tcp[2] = 0.012;
                    go_to_input_tcp(&robot_control, &robot_receive, &robot->control_state, target_tcp, robot_speed, robot_acc);
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    gripper.close_async(&robot->control_state);
                    break;
                }
                 
                case DescendToReacquireBall:  // takes robot down to the table to reacquire a ball
                {
                    double target_tcp[6]{0.0}; 
                    for (int i = 0; i < 6; i++)
                    {
                        target_tcp[i] = robot->current_robot_pose_info.tcp_wrt_base[i];
                    }
                    target_tcp[0] = 0;
                    target_tcp[2] = 0.05;
                    go_to_input_tcp(&robot_control, &robot_receive, &robot->control_state, target_tcp, robot_speed, robot_acc);

                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    gripper.open_sync(&robot->control_state,60);

                    target_tcp[2] = 0.005;
                    go_to_input_tcp(&robot_control, &robot_receive, &robot->control_state, target_tcp, robot_speed, robot_acc);


                    break;
                }





                case GoToTargetPoseWrtRig:
                {
                    std::cout << "GoToTargetPoseWrtRig" << std::endl;
                    vec3 target_tcp_wrt_rig = {robot->target_robot_pose_info.tcp_wrt_rig[0], robot->target_robot_pose_info.tcp_wrt_rig[1], robot->target_robot_pose_info.tcp_wrt_rig[2]};
                    go_to_target_pose_wrt_rig(&robot_control, &robot_receive, &robot->transforms, &robot->control_state, target_tcp_wrt_rig, robot_speed, robot_acc);
                    break;
                }
                case JogZPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_Z,FLAG_UP);
                    break;
                }
                case JogZMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_Z,FLAG_DOWN);
                    break;
                }
                case JogYPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_Y,FLAG_UP);
                    break;
                }
                case JogYMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_Y,FLAG_DOWN);
                    break;
                }
                case JogXPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_X,FLAG_UP);
                    break;
                }
                case JogXMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_pos,ID_AXIS_X,FLAG_DOWN);
                    break;
                }
                case JogRZPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RZ,FLAG_UP);
                    break;
                }
                case JogRZMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RZ,FLAG_DOWN);
                    break;
                }
                case JogRYPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RY,FLAG_UP);
                    break;
                }
                case JogRYMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RY,FLAG_DOWN);
                    break;
                }
                case JogRXPlus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RX,FLAG_UP);
                    break;
                }
                case JogRXMinus:
                {
                    jog_tcp(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_tcp_rot,ID_AXIS_RX,FLAG_DOWN);
                    break;
                }
                case JogJ1Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J1,FLAG_UP);
                    break;
                }
                case JogJ1Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J1,FLAG_DOWN);
                    break;
                }
                case JogJ2Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J2,FLAG_UP);
                    break;
                }
                case JogJ2Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J2,FLAG_DOWN);
                    break;
                }   
                case JogJ3Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J3,FLAG_UP);
                    break;
                }   
                case JogJ3Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J3,FLAG_DOWN);
                    break;
                }   
                case JogJ4Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J4,FLAG_UP);
                    break;
                }
                case JogJ4Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J4,FLAG_DOWN);
                    break;
                }
                case JogJ5Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J5,FLAG_UP);
                    break;
                }
                case JogJ5Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J5,FLAG_DOWN);
                    break;
                }
                case JogJ6Plus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J6,FLAG_UP);
                    break;
                }   
                case JogJ6Minus:
                {
                    jog_joints(&robot_control, &robot_receive, &robot->control_state, robot_speed, robot_acc, delta_jog_joint,ID_AXIS_J6,FLAG_DOWN);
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