#ifndef TASKSTATEMACHINE
#define TASKSTATEMACHINE
#include "robot_base.h"
#include "robot_thread.h"
#include "utility.h"
#include "spdlog/spdlog.h"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"

void shuffle(std::vector<int>& arr, int n) {
    for(int i = n-1; i >= 1; i--) {
        int j = rand() % (i+1);
        int temp = arr[i];
        arr[i] = arr[j];
        arr[j] = temp;
    }
}

void generate_random_permutation(std::vector<int>& arr, int num_uniq_trials) {
    for(int i = 0; i < num_uniq_trials; i++) {
        arr[i] = i;
    }

    srand(time(NULL));
    shuffle(arr, num_uniq_trials);
    for (int i = 0; i < num_uniq_trials; i++) {
        std::cout << arr[i] << std::endl;;
    }
}

void ramp_obstacle_task_state_machine(Curriculum* curriculum, RobotRig* robot_rig, ShelterContext* shelter_context, std::shared_ptr<spdlog::logger> my_logger)
{
    my_logger->info(curriculum->name);
    curriculum->state = TR_IDLE;
    if (curriculum->random_permutation) {
        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
    }

    RigidObject* ramps = robot_rig->ramps;
    RigidObject* balls = robot_rig->balls;
    RigidObject* obstacles = robot_rig->obstacles;

    ThreadMessage action;

    while(curriculum->activate) 
    {
        // std::cout << curriculum->state << std::endl;
        switch (curriculum->state) 
        {
            case TR_START_NEW:
            {
                my_logger->info(TrialStateNames[curriculum->state]);

                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                my_logger->info(trial->name);
                my_logger->info("ball height: {:03.2f}, {:03.2f}, {:03.2f}", trial->balls[0].xyz.z, trial->balls[1].xyz.z, trial->balls[2].xyz.z);

                for (int i = 0; i < 3; i++) {
                    // go through each robot to send robot action
                    
                    // ramp
                    ObjectVariables* current_state_v = &ramps[i].t_state; // current ramp state
                    ObjectVariables* next_state_v = &trial->ramps[i]; // next ramp state
                    
                    if (current_state_v->state == OFFARENA && next_state_v->state == ONARENA) {
                        // add object to arena
                        set_next_ramp_tcp(&ramps[i], next_state_v, &robot_rig->robots[i]);                        
                        set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);

                        if (trial->balls[i].state == ONRAMP) {
                            {
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabObjectFloor, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceObjectAt, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);

                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                g_robot_state[i] = RobotBusy;
                            }
                        } else if (trial->balls[i].state == ONRAMPFAKE) {
                            {
                                // distractor ramp 
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabObjectFloor, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceObjectAt, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);

                                action =  {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);

                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == OFFARENA) {
                        // remove ojbect from arena
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {PutObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == ONARENA) {
                        if (object_moved(current_state_v, next_state_v)) {
                            // replace object
                            set_next_ramp_tcp(&ramps[i], next_state_v, &robot_rig->robots[i]);                        
                            set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                            
                            if (trial->balls[i].state == ONRAMP) {
                                {
                                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                    action = {ReplaceObject, &ramps[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {GrabBall, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {PlaceBallRamp, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    g_robot_state[i] = RobotBusy;
                                }
                            } else if (trial->balls[i].state == ONRAMPFAKE) {
                                {
                                    // distractor ramp 
                                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                    action = {ReplaceObject, &ramps[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action =  {CloseGripper, NULL};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {PlaceBallRamp, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);
                                    
                                    g_robot_state[i] = RobotBusy;
                                }
                            }
                        } else {
                            if (trial->balls[i].state == ONRAMP) {
                                if (fabs(balls[i].t_state.xyz.z - trial->balls[i].xyz.z) > 1e-5) {
                                    set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                                }
                                // grab ball only
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;  
                            } else if (trial->balls[i].state == ONRAMPFAKE) {
                                action =  {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    }

                    // for obstacle
                    current_state_v = &obstacles[i].t_state; // current obstacle state
                    next_state_v = &trial->obstacles[i]; // next obstacle state
                    
                    if (current_state_v->state == OFFARENA && next_state_v->state == ONARENA) {
                        // add object to arena
                        set_next_obstacle_tcp(&obstacles[i], next_state_v, &robot_rig->robots[i]);
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {GrabObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            
                            action = {PlaceObjectAtThenHome, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == OFFARENA) {
                        // remove ojbect from arena
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {PutObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == ONARENA) {
                        if (object_moved(current_state_v, next_state_v)) {
                            // replace object
                            set_next_obstacle_tcp(&obstacles[i], next_state_v, &robot_rig->robots[i]);                        
                            {
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {ReplaceObjectThenHome, &obstacles[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    }
                }                
                curriculum->state = TR_WAIT_SETUP;
                break;
            }
            case TR_WAIT_SETUP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);

                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                curriculum->state = TR_OPEN_DOOR;
                break;
            }
            case TR_OPEN_DOOR:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                if (!shelter_context->offline) {
                    ENetPacket *packet = enet_packet_create("Open Door", strlen("Open Door") + 1, ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context->peer, 0, packet);
                }
                shelter_context->entry_open = true;
                curriculum->state = TR_WAIT_BALL_TRIGGER;
                break;
            }
            case TR_BALL_DROP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                for (uint i = 0; i<3; i++) {
                    if (trial->balls[i].state == ONRAMP || trial->balls[i].state == ONRAMPFAKE ) 
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                        action = {DropBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_GIVE_BALL:
            {
                // Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                // // get the idle robot to drop a ball
                // std::vector<int> idle_robot;
                // for (uint i = 0; i<3; i++) {
                //     if (trial->balls[i].state == ONARENA) {
                //         idle_robot.push_back(i);
                //     }
                // }
                // int select_idx = rand() % idle_robot.size();
                // int which_robot = idle_robot[select_idx];
                my_logger->info(TrialStateNames[curriculum->state]);

                int which_robot = 1;
                ObjectVariables give_ball_state = {ONARENA, {-500, 0, 180}}; 
                
                // need to update ball tcp 
                // set_next_ball_tcp(&balls[which_robot], &trial->balls[which_robot], &robot_rig->robots[which_robot]);
                set_next_ball_tcp(&balls[which_robot], &give_ball_state, &robot_rig->robots[which_robot]);
                {
                    const std::lock_guard<std::mutex> lock(g_robot_mutex[which_robot]);

                    action = {GrabBall, &balls[which_robot]};
                    robot_rig->robots[which_robot].queue->push(action);
                    
                    action = {GiveBall, &balls[which_robot]};
                    robot_rig->robots[which_robot].queue->push(action);

                    action = {DropBall, &balls[which_robot]};
                    robot_rig->robots[which_robot].queue->push(action);
                }
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_EXIT: 
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                printf("Exit trial manager.\n");
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                for (int i = 0; i < 3; i++) {
                    if (ramps[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } 
                    }
                }

                for (int i = 0; i < 3; i++) {
                    if (obstacles[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } 
                    }
                }

                curriculum->state = TR_IDLE;
                return;
            }
            default:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }
}

// TODO: reduce code copy
void ramp_only_task_state_machine(Curriculum* curriculum, RobotRig* robot_rig, ShelterContext* shelter_context, std::shared_ptr<spdlog::logger> my_logger)
{
    my_logger->info(curriculum->name);
    curriculum->state = TR_IDLE;
    if (curriculum->random_permutation) {
        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
    }

    RigidObject* ramps = robot_rig->ramps;
    RigidObject* balls = robot_rig->balls;
    RigidObject* obstacles = robot_rig->obstacles;

    ThreadMessage action;

    while(curriculum->activate) {
        // std::cout << curriculum->state << std::endl;        
        switch (curriculum->state) 
        {
            case TR_START_NEW:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                my_logger->info(trial->name);
                my_logger->info("ball height: {:03.2f}, {:03.2f}, {:03.2f}", trial->balls[0].xyz.z, trial->balls[1].xyz.z, trial->balls[2].xyz.z);
                
                for (int i = 0; i < 3; i++) {
                    // go through each robot to send robot action
                    
                    // ramp
                    ObjectVariables* current_state_v = &ramps[i].t_state; // current ramp state
                    ObjectVariables* next_state_v = &trial->ramps[i]; // next ramp state
                    
                    if (current_state_v->state == OFFARENA && next_state_v->state == ONARENA) {
                        // add object to arena
                        set_next_ramp_tcp(&ramps[i], next_state_v, &robot_rig->robots[i]);                        
                        set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);

                        if (trial->balls[i].state == ONRAMP) {
                            {
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabObjectFloor, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceObjectAt, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                g_robot_state[i] = RobotBusy;
                            }
                        } else if (trial->balls[i].state == ONRAMPFAKE) {
                            {
                                // distractor ramp 
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabObjectFloor, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceObjectAt, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);

                                action =  {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);

                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == OFFARENA) {
                        // remove ojbect from arena
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {PutObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == ONARENA) {
                        if (object_moved(current_state_v, next_state_v)) {
                            // replace object
                            set_next_ramp_tcp(&ramps[i], next_state_v, &robot_rig->robots[i]);                        
                            set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                            
                            if (trial->balls[i].state == ONRAMP) {
                                {
                                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                    action = {ReplaceObject, &ramps[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {GrabBall, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);
                                    
                                    action = {PlaceBallRamp, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    g_robot_state[i] = RobotBusy;
                                }
                            } else if (trial->balls[i].state == ONRAMPFAKE) {
                                {
                                    // distractor ramp 
                                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                    action = {ReplaceObject, &ramps[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action =  {CloseGripper, NULL};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {PlaceBallRamp, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);
                                    
                                    g_robot_state[i] = RobotBusy;
                                }
                            }
                        } else {
                            if (trial->balls[i].state == ONRAMP) {
                                if (fabs(balls[i].t_state.xyz.z - trial->balls[i].xyz.z) > 1e-5) {
                                    set_next_ramp_ball_tcp(&ramps[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                                }
                                // grab ball only
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;  
                            } else if (trial->balls[i].state == ONRAMPFAKE) {
                                action =  {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallRamp, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    }

                    // for obstacle
                    current_state_v = &obstacles[i].t_state; // current obstacle state
                    next_state_v = &trial->obstacles[i]; // next obstacle state
                    
                    if (current_state_v->state == OFFARENA && next_state_v->state == ONARENA) {
                        // add object to arena
                        set_next_obstacle_tcp(&obstacles[i], next_state_v, &robot_rig->robots[i]);
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {GrabObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            
                            action = {PlaceObjectAtThenHome, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == OFFARENA) {
                        // remove ojbect from arena
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {PutObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == ONARENA) {
                        if (object_moved(current_state_v, next_state_v)) {
                            // replace object
                            set_next_obstacle_tcp(&obstacles[i], next_state_v, &robot_rig->robots[i]);                        
                            {
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {ReplaceObjectThenHome, &obstacles[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    }
                }

                curriculum->state = TR_WAIT_SETUP;
                break;
            }
            case TR_WAIT_SETUP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                shelter_context->entry_open = true;
                curriculum->state = TR_OPEN_DOOR;
                break;
            }
            case TR_OPEN_DOOR:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                if (!shelter_context->offline) {
                    ENetPacket *packet = enet_packet_create("Open Door", strlen("Open Door") + 1, ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context->peer, 0, packet);
                }
                
                curriculum->state = TR_WAIT_BALL_TRIGGER;
                break;
            }
            case TR_BALL_DROP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                for (uint i = 0; i<3; i++) {
                    if (trial->balls[i].state == ONRAMP || trial->balls[i].state == ONRAMPFAKE ) 
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                        action = {DropBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_GIVE_BALL:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                
                // get the idle robot to drop a ball
                // std::vector<int> idle_robot;
                // for (uint i = 0; i<3; i++) {
                //     if (trial->balls[i].state == ONARENA) {
                //         idle_robot.push_back(i);
                //     }
                // }
                // if (idle_robot.size() != 0) {
                    // int select_idx = rand() % idle_robot.size();
                    // int which_robot = idle_robot[select_idx];

                    int which_robot = 1;
                    ObjectVariables give_ball_state = {ONARENA, {-500, 0, 180}}; 
                    
                    // need to update ball tcp 
                    // set_next_ball_tcp(&balls[which_robot], &trial->balls[which_robot], &robot_rig->robots[which_robot]);
                    set_next_ball_tcp(&balls[which_robot], &give_ball_state, &robot_rig->robots[which_robot]);
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[which_robot]);

                        action = {GrabBall, &balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                        
                        action = {GiveBall, &balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);

                        action = {DropBall, &balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                    }
                // }
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_EXIT: 
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                printf("Exit trial manager.\n");
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                for (int i = 0; i < 3; i++) {
                    if (ramps[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } 
                    }
                }

                for (int i = 0; i < 3; i++) {
                    if (obstacles[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } 
                    }
                }

                curriculum->state = TR_IDLE;
                return;
            }
            default:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }
}


void ball_drop_task_state_machine(Curriculum* curriculum, RobotRig* robot_rig, ShelterContext* shelter_context, std::shared_ptr<spdlog::logger> my_logger)
{
    my_logger->info(curriculum->name);
    curriculum->state = TR_IDLE;
    if (curriculum->random_permutation) {
        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
    }
    
    RigidObject* balls = robot_rig->balls;

    ThreadMessage action;

    while(curriculum->activate) {
        switch (curriculum->state) 
        {
            case TR_START_NEW:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];
                my_logger->info(trial->name);
                my_logger->info("ball height: {:03.2f}, {:03.2f}, {:03.2f}", trial->balls[0].xyz.z, trial->balls[1].xyz.z, trial->balls[2].xyz.z);
                
                std::vector<int> active_robots;
                for (uint i = 0; i<3; i++) {
                    if (trial->balls[i].state == ONARENA) {
                        active_robots.push_back(i);
                    }
                }

                for (uint i=0; i < active_robots.size(); i++) {
                    uint which_robot = active_robots[i]; 
                    set_next_ball_tcp(&balls[which_robot], &trial->balls[which_robot], &robot_rig->robots[which_robot]);
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[which_robot]);

                        action = {GrabBall, &balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                        
                        action = {GiveBall, &balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                        
                        g_robot_state[i] = RobotBusy;
                    }
                }

                curriculum->state = TR_WAIT_SETUP;
            }
            case TR_WAIT_SETUP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                curriculum->state = TR_OPEN_DOOR;
                break;
            }
            case TR_OPEN_DOOR:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                if (!shelter_context->offline) {
                    ENetPacket *packet = enet_packet_create("Open Door", strlen("Open Door") + 1, ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context->peer, 0, packet);
                }
                shelter_context->entry_open = true;
                curriculum->state = TR_WAIT_BALL_TRIGGER;
                break;
            }
            case TR_BALL_DROP:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->trial_order[curriculum->which_trial]];

                std::vector<int> active_robots;
                for (uint i = 0; i<3; i++) {
                    if (trial->balls[i].state == ONARENA) {
                        active_robots.push_back(i);
                    }
                }

                for (uint i=0; i < active_robots.size(); i++)
                {
                    uint which_robot = active_robots[i]; 
                    action = {DropBall, &balls[which_robot]};
                    robot_rig->robots[which_robot].queue->push(action);
                }
                
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_EXIT:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                printf("Exit trial manager.\n");
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                curriculum->state = TR_IDLE;
                return;
            }
            default:
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }
}


#endif