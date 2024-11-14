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
    my_logger->info("curriculum name: " + curriculum->name);
    curriculum->state = TR_IDLE;

    RigidObject* ramps = robot_rig->ramps;
    RigidObject* balls = robot_rig->balls;
    RigidObject* obstacles = robot_rig->obstacles;
    RigidObject* give_balls = robot_rig->give_balls;
    RigidObject* containers = robot_rig->containers;
    RigidObject* movable_cube = &robot_rig->movable_cube;

    ThreadMessage action;
    int closest_robot_idx;
    int ball_closest_robot_idx;
    srand(time(NULL));
    
    while(curriculum->activate) 
    {
        // std::cout << curriculum->state << std::endl;
        switch (curriculum->state) 
        {
            // TODO: refactor this code 
            case TR_START_NEW:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->which_trial];
                my_logger->info("trial name: " + trial->name);
                my_logger->info("ball height: {:03.2f}; {:03.2f}; {:03.2f}", trial->balls[0].xyz.z, trial->balls[1].xyz.z, trial->balls[2].xyz.z);

                if (trial->movable_ball.state == ONCUBE) {
                    // find closest robot
                    vec3 target_location;
                    target_location ={movable_cube->t_state.xyz.x + trial->movable_ball.xyz.x, 
                                    movable_cube->t_state.xyz.y + trial->movable_ball.xyz.y, 
                                    trial->movable_ball.xyz.z};
                    f32 closest_dist;
                    find_closest_robot(robot_rig, &target_location, &ball_closest_robot_idx, &closest_dist);
                    std::cout << "cloeset robot: "<< ball_closest_robot_idx << ", " << ball_closest_robot_idx << std::endl;

                    ObjectVariables next_ball_on_cube;
                    next_ball_on_cube.xyz = target_location;
                    set_next_ball_tcp(&balls[ball_closest_robot_idx], &next_ball_on_cube, &robot_rig->robots[ball_closest_robot_idx]);
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[ball_closest_robot_idx]);
                        action = {GrabBall, &balls[ball_closest_robot_idx]};
                        robot_rig->robots[ball_closest_robot_idx].queue->push(action);
                        action = {GiveBallFlat, &balls[ball_closest_robot_idx]};
                        robot_rig->robots[ball_closest_robot_idx].queue->push(action);
                        g_robot_state[ball_closest_robot_idx] = RobotBusy;
                    }
                } else if (trial->movable_ball.state == ONARENA) {                    
                    // find cloeset robot to the cube                    
                    f32 closest_dist;
                    find_closest_robot(robot_rig, &movable_cube->t_state.xyz, &closest_robot_idx, &closest_dist);
                    ObjectVariables next_state_v;
                    next_state_v.xyz = {0, 0, movable_cube->t_state.xyz.z};
                    next_state_v.rz = movable_cube->t_state.rz;
                    bool object_has_moved = object_moved(&movable_cube->t_state, &next_state_v, 3.0f, 0.06);
                    std::cout << movable_cube->t_state.rz << std::endl;
                    std::cout << next_state_v.rz << std::endl;


                    std::cout << "object has moved:" << object_has_moved << std::endl; 

                    set_next_movablecube_tcp(movable_cube, &next_state_v, &robot_rig->robots[closest_robot_idx]);                        


                    find_closest_robot(robot_rig, &trial->movable_ball.xyz, &ball_closest_robot_idx, &closest_dist);
                    // find closest robot
                    set_next_ball_tcp(&balls[ball_closest_robot_idx], &trial->movable_ball, &robot_rig->robots[ball_closest_robot_idx]);

                    if (ball_closest_robot_idx == closest_robot_idx)
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[closest_robot_idx]);                                
                        if (object_has_moved) {
                            action = {ReplaceObjectVision, movable_cube};
                            robot_rig->robots[closest_robot_idx].queue->push(action);
                        }
                        action = {GrabBall, &balls[closest_robot_idx]};
                        robot_rig->robots[closest_robot_idx].queue->push(action);
                        action = {GiveBallFlat, &balls[closest_robot_idx]};
                        robot_rig->robots[closest_robot_idx].queue->push(action);
                        g_robot_state[closest_robot_idx] = RobotBusy;
                    } else {

                        if (object_has_moved)
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[closest_robot_idx]);                                
                            action = {ReplaceObjectVisionThenHome, movable_cube};
                            robot_rig->robots[closest_robot_idx].queue->push(action);
                            g_robot_state[closest_robot_idx] = RobotBusy;
                        }

                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[ball_closest_robot_idx]);                                
                            action = {GrabBall, &balls[ball_closest_robot_idx]};
                            robot_rig->robots[ball_closest_robot_idx].queue->push(action);
                            action = {GiveBallFlat, &balls[ball_closest_robot_idx]};
                            robot_rig->robots[ball_closest_robot_idx].queue->push(action);
                            g_robot_state[ball_closest_robot_idx] = RobotBusy;
                        }
                    }
                }

                for (int i = 0; i < 3; i++) {
                    // container
                    ObjectVariables* current_state_v = &containers[i].t_state; // current ramp state
                    ObjectVariables* next_state_v = &trial->containers[i]; // next ramp state
                    if (current_state_v->state == OFFARENA && next_state_v->state == ONARENA) {
                        set_next_container_tcp(&containers[i], next_state_v, &robot_rig->robots[i]);
                        set_next_container_ball_tcp(&containers[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);

                        if (trial->balls[i].state == ONCONTAINER) {
                            {
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabObjectFloor, &containers[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceObjectAt, &containers[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);

                                action = {PlaceBallOn, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == OFFARENA) {
                        // remove ojbect from arena
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {PutObjectFloor, &containers[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    } else if (current_state_v->state == ONARENA && next_state_v->state == ONARENA) {
                        // routine for removing ball, and then put onto new location
                        if (object_moved(current_state_v, next_state_v, 1e-3, 1e-3)) {
                            // replace object
                            set_next_container_tcp(&containers[i], next_state_v, &robot_rig->robots[i]);
                            set_next_container_ball_tcp(&containers[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                           
                            if (trial->balls[i].state == ONCONTAINER) {
                                {
                                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                    action = {ReplaceObject, &containers[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {GrabBall, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    action = {PlaceBallOn, &balls[i]};
                                    robot_rig->robots[i].queue->push(action);

                                    g_robot_state[i] = RobotBusy;
                                }
                            }
                        } else {
                            if (trial->balls[i].state == ONCONTAINER) {
                                if (fabs(balls[i].t_state.xyz.z - trial->balls[i].xyz.z) > 1e-5) {
                                    set_next_container_ball_tcp(&containers[i], &balls[i], &trial->balls[i], &robot_rig->robots[i]);
                                }
                                // grab ball only
                                const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                                action = {GrabBall, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallOn, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;  
                            }
                        }
                    }

                    // ramp
                    current_state_v = &ramps[i].t_state; // current ramp state
                    next_state_v = &trial->ramps[i]; // next ramp state
                    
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

                                action = {PlaceBallOn, &balls[i]};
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

                                action = {PlaceBallOn, &balls[i]};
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
                        if (object_moved(current_state_v, next_state_v, 1e-3, 1e-3)) {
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

                                    action = {PlaceBallOn, &balls[i]};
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

                                    action = {PlaceBallOn, &balls[i]};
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
                                
                                action = {PlaceBallOn, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;  
                            } else if (trial->balls[i].state == ONRAMPFAKE) {
                                action =  {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);
                                
                                action = {PlaceBallOn, &balls[i]};
                                robot_rig->robots[i].queue->push(action);
                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    }

                    // ball on arena, TODO: change logic to check ball first, have confict when taking ramp off, and then put ball on
                    if (trial->balls[i].state == ONARENA) {
                        set_next_ball_tcp(&balls[i], &trial->balls[i], &robot_rig->robots[i]);
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {GrabBall, &balls[i]};
                            robot_rig->robots[i].queue->push(action);
                            action = {GiveBall, &balls[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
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
                        if (object_moved(current_state_v, next_state_v, 1e-3, 1e-3)) {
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
                Trial* trial = &curriculum->exp_curr[curriculum->which_trial];
                for (uint i = 0; i<3; i++) {
                    std::cout << trial->balls[i].state << std::endl;
                    if (trial->balls[i].state == ONCONTAINER || trial->balls[i].state == ONRAMP || trial->balls[i].state == ONRAMPFAKE || trial->balls[i].state == ONARENA) 
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                        action = {DropBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }

                if (trial->movable_ball.state == ONCUBE || trial->movable_ball.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[ball_closest_robot_idx]);
                        action = {DropBall, &balls[ball_closest_robot_idx]};
                        robot_rig->robots[ball_closest_robot_idx].queue->push(action);
                        g_robot_state[ball_closest_robot_idx] = RobotBusy;
                    }  
                }

                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_GIVE_BALL:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                Trial* trial = &curriculum->exp_curr[curriculum->which_trial];
                
                // get the idle robot to drop a ball
                std::vector<int> idle_robot;
                for (uint i = 0; i<3; i++) {
                    if (trial->give_balls[i].state == ONARENA) {
                        idle_robot.push_back(i);
                    }
                }
                if (idle_robot.size() != 0) {
                    int select_idx = rand() % idle_robot.size();
                    int which_robot = idle_robot[select_idx];

                    // need to update ball tcp 
                    set_next_ball_tcp(&give_balls[which_robot], &trial->give_balls[which_robot], &robot_rig->robots[which_robot]);
                    {
                        const std::lock_guard<std::mutex> lock(g_robot_mutex[which_robot]);

                        action = {GrabBall, &give_balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                        
                        action = {GiveBall, &give_balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);

                        action = {DropBall, &give_balls[which_robot]};
                        robot_rig->robots[which_robot].queue->push(action);
                    }
                }
                curriculum->state = TR_WAIT_RAT_FETCH;
                break;
            }
            case TR_CLEAN:
            {
                my_logger->info(TrialStateNames[curriculum->state]);
                for (int i = 0; i < 3; i++) {
                    // container
                    if (containers[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);                                
                            action = {EmptyContainer, &containers[i]};
                            robot_rig->robots[i].queue->push(action);
                            
                            action = {PlaceObjectAt, &containers[i]};
                            robot_rig->robots[i].queue->push(action);
                                                        
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                }
                // wait for cleaning done
                for (int i=0; i<3; i++) {
                    while(g_robot_state[i] != RobotIdle) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                }
                curriculum->state = TR_START_NEW;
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

                for (int i = 0; i < 3; i++) {
                    if (containers[i].t_state.state == ONARENA) {
                        {
                            const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                            action = {PutObjectFloor, &containers[i]};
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

#endif