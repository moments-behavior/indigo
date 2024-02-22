#include "robot_primitives.h"
#include "robot_base.h"
#include "shelter_base.h"

static double above_arena_j[6] = {-1.4784095923053187, -1.4068554204753418, -1.6802167892456055, -1.625397344628805, 1.5698368549346924, 0.07317686080932617};
static double above_arena_tcp[6] = {-0.1200158426479981, -0.6039734090245398, 0.455254498850331, 0.029321455246183833, -3.13940177664598, 0.0005868283794434585};

// touch training
static double full_zero_j[6]    = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

// for pick and place
static double home_j[6]      = {0, -1.83260, 1.83260, -1.57080, -1.57080, 0.00000};
static double neutral_j[6]      = {1.57080, -1.83260, 1.83260, -1.57080, -1.57080, 0.00000};
static double folded_j[6]       = {1.57080, -2.09440, 2.49582, -5.58505, -1.57080, 0.00000};
static double pick_top_j[6]     = {-2.21517, -2.40978, 2.41833, -1.57656, -1.56818, -0.64699};

static double delta_z           = 0.02; 
static double delta_jog_tcp_pos         = 0.002;
static double delta_jog_tcp_rot         = 0.02;
static double delta_jog_joint           = 0.02;

static f32 robot_speed = 1.25;
static f32 robot_acc = 1.25; 



enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

// for each robot
volatile ArmRobotState g_robot_state[2];
std::mutex g_robot_mutex[2];


void wait_to_finish(RobotRig* robot_rig)
{
    // wait till execution to update state
    for (int i=0; i<robot_rig->num_robots; i++) 
    {
        while(g_robot_state[i] != RobotIdle) 
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        
    }
}


// high-levl thread that manages a state machine that reacts to experiment state and composes primitives
void robot_manager(TrialData* trial_data,  Curriculum* curr, Experiment* expt, RobotRig* robot_rig, TSQueue<int>* shelter_queue)
{
    
    printf("Robot manager started.\n");

    std::string trial_info;

    while(trial_data->activate) 
    {
        switch (trial_data->state) 
        {
            case ST_IDLE:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                break;
            }
            
            case ST_HW_READY:
            {

                if(trial_data->event==EVT_GRAB_BALLS)
                {
                    printf("grabbing balls\n");
                    for (u32 i = 0; i < robot_rig->num_robots; i++) 
                    {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            robot_rig->robots[i].queue->push(GrabBalls);                        
                            g_robot_state[i] = RobotBusy;
                        }

                    }
                    wait_to_finish(robot_rig);                    
                    trial_data->state = ST_TRIAL_READY;
                }
                break;
            }

            case ST_TRIAL_READY:
            {
                if(trial_data->event==EVT_SETUP_NEW_SCENE)
                {
                    // printf("current state\n");  
                    // printf("trial: %d, prev_robot: %d, curr robot:%d, chosen robot: %d\n", expt->trial, expt->prev_robot_id, curr->trial[expt->trial].robot_id, expt->robot_id);
                    
                    //bookkeeping previous robot from second trial onwards
                    expt->prev_robot_id = (expt->trial<=0) ? -1 : expt->robot_id;
                 
                    // next trial
                    expt->trial +=1; 
                    
                    // if next angle is 0, use the same robot as in previous trial, else update
                    expt->robot_id = (expt->robot_id < 0) ? expt->prev_robot_id : curr->trial[expt->trial].robot_id; 
                 
                    // update ball positions for this trial                                  
                    expt->ball.x = expt->radius * curr->trial[expt->trial].ball_pos.x + expt->x_shift;                   
                    expt->ball.y = expt->radius * curr->trial[expt->trial].ball_pos.y; 

                    printf("setting up new scene\n");
                    // printf("setting up trial: %d, prev_robot: %d, curr robot:%d, chosen robot: %d\n", expt->trial, expt->prev_robot_id, curr->trial[expt->trial].robot_id, expt->robot_id);
                    // std::string temp_info = "setting up trial: #"   + std::to_string(expt->trial) + " : "
                    //                               + std::to_string(curr->angle_list[expt->trial]) + "deg, with " 
                    //                               + ((expt->robot_id>0)? "left (" : "right (")
                    //                               + robot_rig->robots[expt->robot_id].name  + ")";  
                    // std::cout << temp_info << std::endl;
                    // strncpy(expt->info, temp_info.c_str(),512);                                                    
                    for (int i = 0; i < robot_rig->num_robots; i++) 
                    {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) // place with active robot
                            {
                                robot_rig->robots[i].queue->push(GoNeutral);
                                
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                                
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPlace);
                                robot_rig->robots[i].queue->push(OpenGripper);                    
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(CloseGripper);                    
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            else  // fold the inactive robot
                            {
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                    
                    wait_to_finish(robot_rig);
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_BALL_PLACED;

                }
              
                if(trial_data->event==EVT_SETUP_EASY_SCENE)
                {
                    // update ball positions for this trial                                  
                    expt->ball.x = -0.15;                   
                    expt->ball.y = 0; 
                    expt->robot_id = 0;
                    printf("setting up easy trial\n");
                    
                    for (int i = 0; i < robot_rig->num_robots; i++) 
                    {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) // place with active robot
                            {
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPlace);
                                robot_rig->robots[i].queue->push(OpenGripper);                    
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(CloseGripper);                    
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            else  // fold the inactive robot
                            {
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                   
                    wait_to_finish(robot_rig);
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_BALL_PLACED;
                }
                break;
            }

            case ST_BALL_PLACED:
            {
                if(trial_data->event==EVT_OPEN_DOOR)
                {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;
                    shelter_queue->push(OpenDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                break;
            }


            case ST_ANIMAL_OUT:
            {
                if(trial_data->event==EVT_CLOSE_DOOR)
                {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_IN;
                    shelter_queue->push(CloseDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                else if(trial_data->event == EVT_GIVE_REWARD)
                {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;
                    shelter_queue->push(GiveReward);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                
                break;
            }


            case ST_ANIMAL_IN:
            {
                if(trial_data->event == EVT_OPEN_DOOR)
                {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;                
                    shelter_queue->push(OpenDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                
                else if(trial_data->event == EVT_CLEAR_CURRENT_SCENE)
                {
                    printf("cleaning up current scene\n");
                    for (int i = 0; i < robot_rig->num_robots; i++) 
                    {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) // pick with active robot
                            {
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(OpenGripper);     
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_pick[0] = expt->ball.x;
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_pick[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPick);               
                                robot_rig->robots[i].queue->push(GoNeutral);
                            }
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                    wait_to_finish(robot_rig);
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_TRIAL_READY;
                    
                    // int tmp_prev_robot_id = expt->robot_id;
                    // int tmp_robot_id = (expt->robot_id < 0) ? tmp_prev_robot_id : curr->trial[expt->trial+1].robot_id; 
                    // std::string temp_info = "setting up #"   + std::to_string(expt->trial) + " : "
                    //                               + std::to_string(curr->angle_list[expt->trial]) + "deg, with " 
                    //                               + ((expt->robot_id>0)? "left (" : "right (")
                    //                               + robot_rig->robots[expt->robot_id].name  + ")";  
                    // std::cout << temp_info << std::endl;
                    // char* = temp_info.data();
                    // printf(temp_info)
                    // strncpy(expt->info, temp_info.c_str(),64);                                                    
                    // printf("cleaned up current scene\n");
                    
                }
                break;
            }
            
            case ST_EXIT:
            {
                                      

                if(trial_data->event == EVT_END_SESSION)
                {
                    printf("exit trial manager.\n");        
                    std::cout <<trial_data->activate << std::endl;
                    for (int i = 0; i < robot_rig->num_robots; i++) 
                    {                    
                    
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                        
                            
                            robot_rig->robots[i].queue->push(GoNeutral);
                            expt->ball.x = -0.2;
                            expt->ball.y = -0.2 + 0.4*i;
                            robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                            robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                            robot_rig->robots[i].queue->push(GoPlace);
                            robot_rig->robots[i].queue->push(OpenGripper); 
                            robot_rig->robots[i].queue->push(GoNeutral);  
                            robot_rig->robots[i].queue->push(CloseGripper);                 
                            robot_rig->robots[i].queue->push(GoFold);
                            g_robot_state[i] = RobotBusy;
                        }                    

                    }

                wait_to_finish(robot_rig);
                trial_data->state = ST_IDLE;
                trial_data->event = EVT_WAIT4CMD;
                trial_data->activate = false;
                return;
                }
                
            }
            

            default:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                break;
            }                
        }
    }
}


// low-level thread that spins up the robot(real/sim) and pushes primitives
// sequence of primitives are composed by the high-level experiment thread (above) based on a state machine defined above
void robot_work(RobotData* robot, int robot_idx, double* joint_position, double* gripper_velocity) 
{   

    const char* work_ip;
    if (robot->control_state.offline_mode) 
    {
        work_ip = robot->offline_ip;
    } 
    else {
        work_ip = robot->ip;
    }

    RTDEControlInterface robot_control(work_ip);
    RTDEReceiveInterface robot_receive(work_ip);
    RobotGripper gripper(work_ip, 63352, true, &joint_position[6], gripper_velocity, robot->control_state.offline_mode);
    

    std::thread virtual_robot_thread = std::thread(&sync_virtual_robot_thread, &robot_receive, &gripper, joint_position, robot);
        
    while (robot->control_state.activate) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        while (!robot->queue->empty()) 
        {
            // lock up the robot until the current action from queue is done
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
                case GrabBalls:
                {
                    // neutral --> home --> release gripper --> pick top --> descend --> close gripper --> pick top --> neutral
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed, robot_acc);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, home_j, robot_speed, robot_acc);
                    gripper.move(140);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, pick_top_j, robot_speed, robot_acc);
                    
                    double target_tcp[6]{0.0}; 
                    for (int i = 0; i < 6; i++)
                    {
                        target_tcp[i] = robot->current_robot_pose_info.tcp_wrt_base[i];
                    }
                    
                    target_tcp[2] = 0.012;
                    go_to_input_tcp(&robot_control, &robot_receive, &robot->control_state, target_tcp, robot_speed, robot_acc);
                    gripper.close_async(&robot->control_state);
                    
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, pick_top_j, robot_speed, robot_acc);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed, robot_acc);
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
                                 

                case GoToTargetPoseWrtRig:
                {
                    std::cout << "GoToTargetPoseWrtRig" << std::endl;
                    vec3 target_tcp_wrt_rig = {robot->target_robot_pose_info.tcp_wrt_rig[0], robot->target_robot_pose_info.tcp_wrt_rig[1], robot->target_robot_pose_info.tcp_wrt_rig[2]};
                    go_to_target_pose_wrt_rig(&robot_control, &robot_receive, &robot->transforms, &robot->control_state, target_tcp_wrt_rig, robot_speed, robot_acc);
                    break;
                }
                
            
            }              
        }

        // release the robot after the current action is done
        {
            const std::lock_guard<std::mutex> lock(g_robot_mutex[robot_idx]);
            g_robot_state[robot_idx] = RobotIdle;
        }
    }
    
    robot_control.stopScript();
    virtual_robot_thread.join();
    printf("Robot thread exit\n");
}