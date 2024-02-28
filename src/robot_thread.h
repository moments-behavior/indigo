#include "robot_primitives.h"
#include "robot_base.h"
#include "shelter_base.h"

// touch training
static double full_zero_j[6]    = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

// for pick and place
static double home_j[6]         = {0, -1.83260, 1.83260, -1.57080, -1.57080, 0.00000};
static double neutral_j[6]      = {1.57080, -1.83260, 1.83260, -1.57080, -1.57080, 0.00000};
static double folded_j[6]       = {1.57080, -2.56511,1.97901,-0.984741,-1.57080, 0.0};
static double pick_top_j[6]     = {-2.21517, -2.40978, 2.41833, -1.57656, -1.56818, -0.64699};

double muc_down_direction[6]    = {0, 0, 0, 0, 0, 0};
double muc_down_speed[6]        = {0.0, 0.0, -0.025, 0.0, 0.0, 0.0};  

static double delta_z                   = 0.02; 
static double delta_jog_tcp_pos         = 0.002;
static double delta_jog_tcp_rot         = 0.02;
static double delta_jog_joint           = 0.02;

static f32 robot_speed_j = 1.75;
static f32 robot_speed_l = 1.25;
static f32 robot_acc = 1.25; 


enum ArmRobotState {
    RobotIdle,
    RobotBusy
};

// for each robot
volatile ArmRobotState g_robot_state[2];
std::mutex g_robot_mutex[2];

// holds the the thread until the robot is busy finishing its queue
void wait_to_finish(RobotRig* robot_rig)    {
    // wait till execution to update state
    for (int i=0; i<robot_rig->num_robots; i++)     {
        while(g_robot_state[i] != RobotIdle) 
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        
    }
}

// keeps track of indices for trials and robots
void bookkeep_robots(Curriculum* curr, Experiment* expt, RobotRig* robot_rig)    {
    //bookkeeping previous robot from second trial onwards
    expt->prev_robot_id = curr->trial[expt->trial].robot_id;
    
    // next trial
    expt->trial +=1; 
    
    // if next angle is 0, use the same robot as in previous trial, else update
    expt->robot_id = curr->trial[expt->trial].robot_id; 
    
    // update ball positions for this trial                                  
    expt->ball.x = expt->radius * curr->trial[expt->trial].ball_pos.x + expt->x_shift;                   
    expt->ball.y = expt->radius * curr->trial[expt->trial].ball_pos.y; 
    
    expt->info = "current trial: #" + std::to_string(expt->trial) + " : "
                                    + std::to_string(curr->angle_list[expt->trial]) + "deg, with " 
                                    + ((expt->robot_id>0)? "left (" : "right (")
                                    + robot_rig->robots[expt->robot_id].name  + ")";  
}


// high-levl thread that manages a state machine that reacts to experiment state and composes primitives
void robot_manager(TrialData* trial_data,  Curriculum* curr, Experiment* expt, RobotRig* robot_rig, TSQueue<int>* shelter_queue)    {
    
    printf("Robot manager started.\n");
    expt->info = "session started";

    std::string trial_info;

    while(trial_data->activate) 
    {
        switch (trial_data->state) 
        {
            case ST_IDLE:   {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                break;
            }
            
            case ST_HW_READY:   {

                if(trial_data->event==EVT_GRAB_BALLS)   {
                    
                    printf("grabbing balls\n");
                    expt->info = "grabbing balls";
                    for (u32 i = 0; i < robot_rig->num_robots; i++)     {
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

            case ST_TRIAL_READY:    {
                
                if(trial_data->event==EVT_SETUP_NEW_SCENE)  {
                    
                    bookkeep_robots(curr, expt, robot_rig);                     

                    for (int i = 0; i < robot_rig->num_robots; i++)     {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) { // place with active robot                            
                                robot_rig->robots[i].queue->push(GoNeutral);                                
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;                                
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPlace);
                                if(!robot_rig->robots[i].control_state.offline_mode) {robot_rig->robots[i].queue->push(MoveDownUntilContact);}
                                robot_rig->robots[i].queue->push(OpenGripper);                    
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(CloseGripper);                    
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            else {  // fold the inactive robot                            
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                    
                    wait_to_finish(robot_rig);
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_BALL_PLACED;

                }
              
                if(trial_data->event==EVT_SETUP_EASY_SCENE) {
                    // update ball positions for this trial                                  
                    expt->ball.x = -0.15; //+ expt->x_shift;                   
                    expt->ball.y = 0; 
                    printf("setting up easy trial\n");
                    
                    for (int i = 0; i < robot_rig->num_robots; i++)     {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) {// place with active robot                            
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPlace);
                                if(!robot_rig->robots[i].control_state.offline_mode) {robot_rig->robots[i].queue->push(MoveDownUntilContact);}
                                robot_rig->robots[i].queue->push(OpenGripper);                    
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(CloseGripper);                    
                                robot_rig->robots[i].queue->push(GoFold);
                            }
                            else  {// fold the inactive robot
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

            case ST_BALL_PLACED:    {
                if(trial_data->event==EVT_OPEN_DOOR)    {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;
                    shelter_queue->push(OpenDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                break;
            }


            case ST_ANIMAL_OUT:     {

                if(trial_data->event==EVT_CLOSE_DOOR)   {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_IN;
                    shelter_queue->push(CloseDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }

                else if(trial_data->event == EVT_GIVE_REWARD)   {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;
                    switch (expt->reward_multiplier)    {
                        case REW_1X:
                            shelter_queue->push(GiveReward);
                            break;
                        case REW_2X:
                            shelter_queue->push(GiveReward_Mult1);
                            break;
                        case REW_5X:
                            shelter_queue->push(GiveReward_Mult3);
                            break;

                        expt->reward_multiplier = REW_1X;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            
                break;
            }


            case ST_ANIMAL_IN:  {

                if(trial_data->event == EVT_OPEN_DOOR)  {
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_ANIMAL_OUT;                
                    shelter_queue->push(OpenDoor);
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }                               
                
                else if(trial_data->event == EVT_CLEAR_FOR_NEXT_TRIAL)  {
                    
                    // bookkeeping for next trial
                    bookkeep_robots(curr, expt, robot_rig);
                    
                    printf("clear current scene\n");
                    // generate queue to clear scene                   
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[expt->prev_robot_id]);

                        // pick with active robot                            
                        robot_rig->robots[expt->prev_robot_id].queue->push(GoNeutral);
                        robot_rig->robots[expt->prev_robot_id].queue->push(OpenGripper);     
                        robot_rig->robots[expt->prev_robot_id].target_robot_pose_info.tcp_wrt_rig_pick[0] = robot_rig->robots[expt->prev_robot_id].target_robot_pose_info.tcp_wrt_rig_place[0];
                        robot_rig->robots[expt->prev_robot_id].target_robot_pose_info.tcp_wrt_rig_pick[1] = robot_rig->robots[expt->prev_robot_id].target_robot_pose_info.tcp_wrt_rig_place[1];
                        robot_rig->robots[expt->prev_robot_id].queue->push(GoPick);   
                        if(expt->prev_robot_id == expt->robot_id)            
                            robot_rig->robots[expt->prev_robot_id].queue->push(GoUp);
                        else
                        robot_rig->robots[expt->prev_robot_id].queue->push(GoNeutral);
                        printf("aa2\n");
                        g_robot_state[expt->prev_robot_id] = RobotBusy;        
                    }
                                        
                    // if the same robot is to be moved next, wait till cleanup is done 
                    // TODO -- is there a better way to do this?
                    if(expt->robot_id == expt->prev_robot_id)  {
                        wait_to_finish(robot_rig);
                    }
                    
                    // queue up the next robot to setup scene 
                    printf("setting up new scene\n");
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[expt->robot_id]);

                        // place with active robot                        
                        if(expt->prev_robot_id != expt->robot_id)    
                            robot_rig->robots[expt->robot_id].queue->push(GoNeutral);

                        robot_rig->robots[expt->robot_id].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                        robot_rig->robots[expt->robot_id].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                        robot_rig->robots[expt->robot_id].queue->push(GoPlace);
                        if(!robot_rig->robots[expt->robot_id].control_state.offline_mode) {robot_rig->robots[expt->robot_id].queue->push(MoveDownUntilContact);}
                        robot_rig->robots[expt->robot_id].queue->push(OpenGripper);               
                        robot_rig->robots[expt->robot_id].queue->push(GoNeutral);
                        
                        g_robot_state[expt->robot_id] = RobotBusy;
                    }                    
                    wait_to_finish(robot_rig);
                    
                    // fold both robots
                    for (int i = 0; i < robot_rig->num_robots; i++)     {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            robot_rig->robots[i].queue->push(GoFold);
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                    wait_to_finish(robot_rig);
                    
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_BALL_PLACED;
                    
                   
                }

                else if(trial_data->event == EVT_CLEAR_FOR_EASY_TRIAL)  {
                    
                    // cleanup current scene -- only one robot to be moved
                    printf("cleaning up current scene\n");
                    for (int i = 0; i < robot_rig->num_robots; i++)     {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id)   { // pick with active robot                            
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(OpenGripper);     
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_pick[0] = expt->ball.x;
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_pick[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPick);               
                                robot_rig->robots[i].queue->push(GoUp);
                            }
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                    wait_to_finish(robot_rig);

                    // setup an easy trial with the same robot that just cleaned up
                    expt->ball.x = -0.15 + expt->x_shift;                   
                    expt->ball.y = 0; 
                    printf("setting up easy trial\n");

                    for (int i = 0; i < robot_rig->num_robots; i++)     {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);

                            if(i==expt->robot_id) {     // place with active robot                            
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                                robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                                robot_rig->robots[i].queue->push(GoPlace);
                                if(!robot_rig->robots[i].control_state.offline_mode) {robot_rig->robots[i].queue->push(MoveDownUntilContact);}
                                robot_rig->robots[i].queue->push(OpenGripper);                    
                                robot_rig->robots[i].queue->push(GoNeutral);
                                robot_rig->robots[i].queue->push(CloseGripper);                    
                                robot_rig->robots[i].queue->push(GoFold);
                            }                            
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                   
                    wait_to_finish(robot_rig);
                    trial_data->event = EVT_WAIT4CMD;
                    trial_data->state = ST_BALL_PLACED;
                    
                    expt->info = "easy trial at x= "    + std::to_string(expt->ball.x)  + 
                                             ", y= "    + std::to_string(expt->ball.y)  +   
                                 "\n next trial: #"     + std::to_string(expt->trial+1) + " : "
                                                        + std::to_string(curr->angle_list[expt->trial+1]) + "deg, with " 
                                                        + ((curr->trial[expt->trial+1].robot_id>0)? "left (" : "right (")
                                                        + robot_rig->robots[curr->trial[expt->trial+1].robot_id].name  + ")";  
                   
                }
                break;
            }
            
            case ST_EXIT:       {

                if(trial_data->event == EVT_END_SESSION)    {
                    printf("exit trial manager.\n");        
                    std::cout <<trial_data->activate << std::endl;
                    for (int i = 0; i < robot_rig->num_robots; i++)     {                    
                    
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                                    
                            robot_rig->robots[i].queue->push(GoNeutral);
                            expt->ball.x = -0.2;
                            expt->ball.y = -0.2 + 0.4*i;
                            robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[0] = expt->ball.x;
                            robot_rig->robots[i].target_robot_pose_info.tcp_wrt_rig_place[1] = expt->ball.y;
                            robot_rig->robots[i].queue->push(GoPlace);
                            if(!robot_rig->robots[i].control_state.offline_mode) {robot_rig->robots[i].queue->push(MoveDownUntilContact);}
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
                expt->info = "session ended";
                
                return;
                }
                
            }
            

            default:        {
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
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, home_j, robot_speed_j, robot_acc);
                    break;
                }
                case GoNeutral:
                {
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed_j, robot_acc);
                    break;
                }
                case GoFold:
                {
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, folded_j, robot_speed_j, robot_acc);
                    break;
                }
                case GrabBalls:     // neutral --> home --> release gripper --> pick top --> descend --> close gripper --> pick top --> neutral
                {
                    
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed_j, robot_acc);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, home_j, robot_speed_j, robot_acc);
                    gripper.move(140);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, pick_top_j, robot_speed_j, robot_acc);
                    
                    // // descend
                    double target_tcp[6]{0.0}; 
                    for (int i = 0; i < 6; i++) {
                        target_tcp[i] = robot->current_robot_pose_info.tcp_wrt_base[i];
                    }                    
                    target_tcp[2] = 0.012; 
                    go_to_input_tcp(&robot_control, &robot_receive, &robot->control_state, target_tcp, robot_speed_l, robot_acc);
                    
                    gripper.close_async(&robot->control_state);                    
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, pick_top_j, robot_speed_j, robot_acc);
                    go_to_input_j(&robot_control, &robot_receive, &robot->control_state, neutral_j, robot_speed_j, robot_acc);
                    break;

                }                                    
                case GetRobotState:
                {
                    get_robot_state(&robot_receive,robot->name,&robot->transforms);
                    break;
                }                
                case GoPick:
                {
                    go_to_ball(&robot_control, &robot_receive, &robot->control_state, &robot->transforms, &robot->target_robot_pose_info, robot_speed_l, robot_acc,0);
                    gripper.close_async(&robot->control_state);
                    break;
                }                
                case GoPlace:
                {
                    go_to_ball(&robot_control, &robot_receive, &robot->control_state, &robot->transforms, &robot->target_robot_pose_info, robot_speed_l, robot_acc,1);
                    // std::this_thread::sleep_for(std::chrono::milliseconds(250));
                    // gripper.move(140);
                    break;
                }
                case GoUp:
                {
                    vec3 target_tcp_wrt_rig = {robot->current_robot_pose_info.tcp_wrt_rig[0], robot->current_robot_pose_info.tcp_wrt_rig[1], robot->current_robot_pose_info.tcp_wrt_rig[2]};
                    target_tcp_wrt_rig.z += delta_z;
                    go_to_target_pose_wrt_rig(&robot_control, &robot_receive, &robot->transforms, &robot->control_state, target_tcp_wrt_rig, robot_speed_l, robot_acc);
                    break;
                }
                case MoveDownUntilContact:
                {
                    move_down_until_contact(&robot_control, &robot_receive, &robot->control_state, muc_down_direction, muc_down_speed, robot_acc);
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
