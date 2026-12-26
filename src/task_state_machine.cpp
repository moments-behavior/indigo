#include "task_state_machine.h"
#include "network.h"
#include "robot_base.h"
#include "robot_control.h"

void shuffle(std::vector<int> &arr, int n) {
    for (int i = n - 1; i >= 1; i--) {
        int j = rand() % (i + 1);
        int temp = arr[i];
        arr[i] = arr[j];
        arr[j] = temp;
    }
}

void generate_random_permutation(std::vector<int> &arr, int num_uniq_trials) {
    for (int i = 0; i < num_uniq_trials; i++) {
        arr[i] = i;
    }

    srand(time(NULL));
    shuffle(arr, num_uniq_trials);
    for (int i = 0; i < num_uniq_trials; i++) {
        std::cout << arr[i] << std::endl;
        ;
    }
}

void ramp_obstacle_task_state_machine(Curriculum *curriculum,
                                      RobotRig *robot_rig,
                                      ShelterContext *shelter_context,
                                      std::shared_ptr<spdlog::logger> my_logger,
                                      TSQueue<NetCmd> *netq) {
    my_logger->info("curriculum name: " + curriculum->name);
    curriculum->state = TR_IDLE;

    RigidObject *ramps = robot_rig->ramps;
    RigidObject *balls = robot_rig->balls;
    RigidObject *containers = robot_rig->containers;
    RigidObject *give_balls = robot_rig->give_balls;
    RigidObject *long_obstacles = robot_rig->long_obstacles;
    RigidObject *long_containers = robot_rig->long_containers;

    ThreadMessage action;

    while (curriculum->session_state == SessionRunning) {
        // std::cout << curriculum->state << std::endl;
        switch (curriculum->state) {
        case TR_START_NEW: {
            my_logger->info(TrialStateNames[curriculum->state]);
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];
            my_logger->info("trial name: " + trial->name);
            my_logger->info("trial index: {}", curriculum->which_trial);
            my_logger->info("ball height: {:03.2f}; {:03.2f}; {:03.2f}",
                            trial->balls[0].xyz.z, trial->balls[1].xyz.z,
                            trial->balls[2].xyz.z);

            for (int i = 0; i < 3; i++) {
                ObjectVariables *current_state_v; // current ramp state
                ObjectVariables *next_state_v;    // next ramp state

                // for container
                current_state_v =
                    &containers[i].t_state;           // current obstacle state
                next_state_v = &trial->containers[i]; // next obstacle state

                if (current_state_v->state == OFFARENA &&
                    next_state_v->state == ONARENA) {
                    // add object to arena
                    set_next_container_tcp(&containers[i], next_state_v,
                                           &robot_rig->robots[i], i);
                    // set_next_obstacle_tcp(&containers[i], next_state_v,
                    //                       &robot_rig->robots[i]);

                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {GrabObjectFloor, &containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAtThenHome, &containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == OFFARENA) {
                    // remove ojbect from arena
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &containers[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == ONARENA) {
                    if (object_moved(current_state_v, next_state_v)) {
                        set_next_container_tcp(&containers[i], next_state_v,
                                               &robot_rig->robots[i], i);
                        // set_next_obstacle_tcp(&containers[i], next_state_v,
                        //                       &robot_rig->robots[i]);

                        {
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
                            action = {ReplaceObjectThenHome, &containers[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                }

                // for long container
                current_state_v =
                    &long_containers[i].t_state; // current obstacle state
                next_state_v =
                    &trial->long_containers[i]; // next obstacle state

                if (current_state_v->state == OFFARENA &&
                    next_state_v->state == ONARENA) {
                    // add object to arena
                    set_next_longcontainer_tcp(&long_containers[i],
                                               next_state_v,
                                               &robot_rig->robots[i], i);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {GrabObjectFloor, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAtThenHome, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == OFFARENA) {
                    // remove ojbect from arena
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == ONARENA) {
                    if (object_moved(current_state_v, next_state_v)) {
                        set_next_longcontainer_tcp(&long_containers[i],
                                                   next_state_v,
                                                   &robot_rig->robots[i], i);
                        {
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
                            action = {ReplaceObjectThenHome,
                                      &long_containers[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                }

                // for long obstacles
                current_state_v =
                    &long_obstacles[i].t_state; // current obstacle state
                next_state_v = &trial->long_obstacles[i]; // next obstacle state

                if (current_state_v->state == OFFARENA &&
                    next_state_v->state == ONARENA) {
                    // add object to arena
                    set_next_obstacle_tcp(&long_obstacles[i], next_state_v,
                                          &robot_rig->robots[i]);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {GrabObjectFloor, &long_obstacles[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAtThenHome, &long_obstacles[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == OFFARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &long_obstacles[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == ONARENA) {
                    if (object_moved(current_state_v, next_state_v)) {
                        set_next_obstacle_tcp(&long_obstacles[i], next_state_v,
                                              &robot_rig->robots[i]);
                        {
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
                            action = {ReplaceObjectThenHome,
                                      &long_obstacles[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                }

                // ramp
                current_state_v = &ramps[i].t_state; // current ramp state
                next_state_v = &trial->ramps[i];     // next ramp state

                if (current_state_v->state == OFFARENA &&
                    next_state_v->state == ONARENA) {
                    // add object to arena
                    set_next_ramp_tcp(&ramps[i], next_state_v,
                                      &robot_rig->robots[i]);
                    set_next_ramp_ball_tcp(&ramps[i], &balls[i],
                                           &trial->balls[i],
                                           &robot_rig->robots[i]);

                    if (trial->balls[i].state == ONRAMP) {
                        {
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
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
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
                            action = {GrabObjectFloor, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);

                            action = {PlaceObjectAt, &ramps[i]};
                            robot_rig->robots[i].queue->push(action);

                            action = {CloseGripper, NULL};
                            robot_rig->robots[i].queue->push(action);

                            action = {PlaceBallOn, &balls[i]};
                            robot_rig->robots[i].queue->push(action);

                            g_robot_state[i] = RobotBusy;
                        }
                    } else {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {GrabObjectFloor, &ramps[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAtThenHome, &ramps[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == OFFARENA) {
                    // remove ojbect from arena
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &ramps[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                } else if (current_state_v->state == ONARENA &&
                           next_state_v->state == ONARENA) {
                    if (object_moved(current_state_v, next_state_v)) {
                        // replace object
                        set_next_ramp_tcp(&ramps[i], next_state_v,
                                          &robot_rig->robots[i]);

                        set_next_ramp_ball_tcp(&ramps[i], &balls[i],
                                               &trial->balls[i],
                                               &robot_rig->robots[i]);

                        if (trial->balls[i].state == ONRAMP) {
                            {
                                const std::lock_guard<std::mutex> lock(
                                    g_robot_mutex[i]);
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
                                const std::lock_guard<std::mutex> lock(
                                    g_robot_mutex[i]);
                                action = {ReplaceObject, &ramps[i]};
                                robot_rig->robots[i].queue->push(action);

                                action = {CloseGripper, NULL};
                                robot_rig->robots[i].queue->push(action);

                                action = {PlaceBallOn, &balls[i]};
                                robot_rig->robots[i].queue->push(action);

                                g_robot_state[i] = RobotBusy;
                            }
                        }
                    } else {
                        if (trial->balls[i].state == ONRAMP) {
                            if (fabs(balls[i].t_state.xyz.z -
                                     trial->balls[i].xyz.z) > 1e-5) {
                                set_next_ramp_ball_tcp(&ramps[i], &balls[i],
                                                       &trial->balls[i],
                                                       &robot_rig->robots[i]);
                            }
                            // grab ball only
                            const std::lock_guard<std::mutex> lock(
                                g_robot_mutex[i]);
                            action = {GrabBall, &balls[i]};
                            robot_rig->robots[i].queue->push(action);

                            action = {PlaceBallOn, &balls[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        } else if (trial->balls[i].state == ONRAMPFAKE) {
                            action = {GoAboveArena, NULL};
                            robot_rig->robots[i].queue->push(action);

                            action = {CloseGripper, NULL};
                            robot_rig->robots[i].queue->push(action);

                            action = {PlaceBallOn, &balls[i]};
                            robot_rig->robots[i].queue->push(action);
                            g_robot_state[i] = RobotBusy;
                        }
                    }
                }

                // ball on arena, TODO: change logic to check ball first, have
                // confict when taking ramp off, and then put ball on
                if (trial->balls[i].state == ONARENA) {
                    set_next_ball_tcp(&balls[i], &trial->balls[i],
                                      &robot_rig->robots[i]);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {GrabBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        action = {GiveBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                } else if (trial->balls[i].state == ONCONTAINER) {
                    set_next_container_ball_tcp(&containers[i], &balls[i],
                                                &trial->balls[i],
                                                &robot_rig->robots[i]);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);

                        action = {GrabBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceBallOn, &balls[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (trial->balls[i].state == ONCONTAINERFAKE) {
                    // distractor container: mime grab/place without dispensing
                    set_next_container_ball_tcp(&containers[i], &balls[i],
                                                &trial->balls[i],
                                                &robot_rig->robots[i]);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);

                        action = {GoAboveArena, NULL};
                        robot_rig->robots[i].queue->push(action);

                        action = {CloseGripper, NULL};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceBallOn, &balls[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                } else if (trial->balls[i].state == ONLONGCONTAINER) {
                    set_next_container_ball_tcp(&long_containers[i], &balls[i],
                                                &trial->balls[i],
                                                &robot_rig->robots[i]);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);

                        action = {GrabBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceBallOn, &balls[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                }
            }
            if (!trial->is_close_loop) {
                curriculum->state = TR_BALL_DROP_VISION;
            } else {
                curriculum->state = TR_WAIT_SETUP;
            }
            break;
        }
        case TR_WAIT_SETUP: {
            my_logger->info(TrialStateNames[curriculum->state]);

            for (int i = 0; i < 3; i++) {
                while (g_robot_state[i] != RobotIdle) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            if (curriculum->trial_counter == 1 ||
                (!curriculum->auto_door_open)) {
                curriculum->state = TR_WAIT_OPEN_DOOR;
            } else {
                curriculum->state = TR_OPEN_DOOR;
            }
            break;
        }
        case TR_OPEN_DOOR: {
            my_logger->info(TrialStateNames[curriculum->state]);
            if (!shelter_context->offline) {
                shelter_entry_door_open(*netq);
            }
            shelter_context->entry_open = true;
            if (curriculum->curr_mode == ClimbTask) {
                curriculum->state = TR_CLIMB_HOLD;
                break;
            }
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];
            if (!trial->is_close_loop) {
                curriculum->state = TR_WAIT_RAT_FETCH;
            } else {
                curriculum->state = TR_WAIT_BALL_TRIGGER;
            }
            break;
        }
        case TR_BALL_DROP: {
            my_logger->info(TrialStateNames[curriculum->state]);
            std::cout << "task state machine: ball_drop" << std::endl;
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];
            for (uint i = 0; i < 3; i++) {
                if (trial->balls[i].state != OFFARENA) {
                    bool will_reposition =
                        (trial->containers_after[i].state == ONARENA) &&
                        (containers[i].t_state.state == ONARENA);

                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                    if (will_reposition) {
                        // Pre-compute the new container TCP so the
                        // ReplaceObjectFromDrop action uses it.
                        set_next_container_tcp(&containers[i],
                                               &trial->containers_after[i],
                                               &robot_rig->robots[i], i);
                        action = {DropBallNoRetreat, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                        action = {ReplaceObjectFromDrop, &containers[i]};
                        robot_rig->robots[i].queue->push(action);
                    } else {
                        action = {DropBall, &balls[i]};
                        robot_rig->robots[i].queue->push(action);
                    }
                    g_robot_state[i] = RobotBusy;
                }
            }
            curriculum->state = TR_SIMULATE_BALL;
            break;
        }
        case TR_BALL_DROP_VISION: {
            my_logger->info(TrialStateNames[curriculum->state]);
            std::cout << "task state machine: ball_drop" << std::endl;
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];
            for (uint i = 0; i < 3; i++) {
                if (trial->balls[i].state == ONRAMP ||
                    trial->balls[i].state == ONRAMPFAKE ||
                    trial->balls[i].state == ONARENA) {
                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                    action = {DropBall, &balls[i]};
                    robot_rig->robots[i].queue->push(action);
                    g_robot_state[i] = RobotBusy;
                }
            }
            curriculum->state = TR_WAIT_SETUP;
            break;
        }
        case TR_OPEN_GRIPPER: {
            std::cout << "task state machine: open gripper" << std::endl;
            my_logger->info(TrialStateNames[curriculum->state]);
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];
            for (uint i = 0; i < 3; i++) {
                if (trial->balls[i].state == ONARENA) {
                    const std::lock_guard<std::mutex> lock(g_robot_mutex[i]);
                    action = {OpenGripper, NULL};
                    robot_rig->robots[i].queue->push(action);
                    g_robot_state[i] = RobotBusy;
                }
            }
            curriculum->state = TR_WAIT_ROBOT_MOVE_AWAY;
            break;
        }
        case TR_GIVE_BALL: {
            my_logger->info(TrialStateNames[curriculum->state]);
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];

            // get the idle robot to drop a ball
            std::vector<int> idle_robot;
            for (uint i = 0; i < 3; i++) {
                if (trial->give_balls[i].state == ONARENA) {
                    idle_robot.push_back(i);
                }
            }
            if (idle_robot.size() != 0) {
                int select_idx = rand() % idle_robot.size();
                int which_robot = idle_robot[select_idx];

                // need to update ball tcp
                set_next_ball_tcp(&give_balls[which_robot],
                                  &trial->give_balls[which_robot],
                                  &robot_rig->robots[which_robot]);
                {
                    const std::lock_guard<std::mutex> lock(
                        g_robot_mutex[which_robot]);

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
        case TR_CLEAN: {
            my_logger->info(TrialStateNames[curriculum->state]);
            for (int i = 0; i < 3; i++) {
                // container
                if (containers[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {EmptyContainer, &containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAt, &containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                }
                // long container
                if (long_containers[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {EmptyContainer, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        action = {PlaceObjectAt, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);

                        g_robot_state[i] = RobotBusy;
                    }
                }
            }
            // wait for cleaning done
            for (int i = 0; i < 3; i++) {
                while (g_robot_state[i] != RobotIdle) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            curriculum->state = TR_START_NEW;
            break;
        }
        case TR_REPOSITION_CONTAINERS: {
            my_logger->info(TrialStateNames[curriculum->state]);
            Trial *trial = &curriculum->exp_curr[curriculum->which_trial];

            // Edge case: a robot needs to reposition its container but had no
            // ball this trial, so TR_BALL_DROP never queued the combined
            // action. Queue a standalone replace for those robots.
            for (int i = 0; i < 3; i++) {
                ObjectVariables *after_v = &trial->containers_after[i];
                if (trial->balls[i].state == OFFARENA &&
                    containers[i].t_state.state == ONARENA &&
                    after_v->state == ONARENA) {
                    set_next_container_tcp(&containers[i], after_v,
                                           &robot_rig->robots[i], i);
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {ReplaceObjectThenHome, &containers[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
            }

            // Wait for drop+replace (queued in TR_BALL_DROP) to finish.
            // t_state was already committed to the AFTER position by
            // set_next_container_tcp in TR_BALL_DROP.
            for (int i = 0; i < 3; i++) {
                while (g_robot_state[i] != RobotIdle) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }

            curriculum->state = TR_WAIT_RAT_FETCH;
            break;
        }
        case TR_CLIMB_PRESENT: {
            // The closest robot that can reach the target takes a ball from its
            // dispenser and holds it there (give_ball: from 100 mm above, then
            // straight down). The GUI picked the robot (climb_reach).
            my_logger->info(TrialStateNames[curriculum->state]);
            const int r = curriculum->climb_robot;
            ObjectVariables target;
            target.state = ONARENA;
            target.xyz = curriculum->climb_target;
            my_logger->info("climb: {} holds the ball at {:.0f}, {:.0f}, {:.0f}",
                            robot_rig->robots[r].name, target.xyz.x,
                            target.xyz.y, target.xyz.z);
            set_next_ball_tcp(&give_balls[r], &target, &robot_rig->robots[r]);
            {
                const std::lock_guard<std::mutex> lock(g_robot_mutex[r]);
                action = {GrabBall, &give_balls[r]};
                robot_rig->robots[r].queue->push(action);
                action = {GiveBall, &give_balls[r]};
                robot_rig->robots[r].queue->push(action);
                g_robot_state[r] = RobotBusy;
            }
            // wait for it, then the door as in the other tasks; TR_OPEN_DOOR
            // goes on to TR_CLIMB_HOLD
            curriculum->state = TR_WAIT_SETUP;
            break;
        }
        case TR_CLIMB_RELEASE: {
            // Open the gripper (the ball may already be gone), rise 100 mm and
            // go home, then the reward choices.
            my_logger->info(TrialStateNames[curriculum->state]);
            const int r = curriculum->climb_robot;
            {
                const std::lock_guard<std::mutex> lock(g_robot_mutex[r]);
                action = {DropBall, &give_balls[r]};
                robot_rig->robots[r].queue->push(action);
                g_robot_state[r] = RobotBusy;
            }
            curriculum->state = TR_WAIT_RAT_FETCH;
            break;
        }
        case TR_EXIT: {
            my_logger->info(TrialStateNames[curriculum->state]);
            printf("Exit trial manager.\n");
            for (int i = 0; i < 3; i++) {
                while (g_robot_state[i] != RobotIdle) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            for (int i = 0; i < 3; i++) {
                if (ramps[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &ramps[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
            }

            for (int i = 0; i < 3; i++) {
                if (containers[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &containers[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
            }

            for (int i = 0; i < 3; i++) {
                if (long_obstacles[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &long_obstacles[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
            }

            for (int i = 0; i < 3; i++) {
                if (long_containers[i].t_state.state == ONARENA) {
                    {
                        const std::lock_guard<std::mutex> lock(
                            g_robot_mutex[i]);
                        action = {PutObjectFloor, &long_containers[i]};
                        robot_rig->robots[i].queue->push(action);
                        g_robot_state[i] = RobotBusy;
                    }
                }
            }

            curriculum->state = TR_IDLE;
            return;
        }
        default: {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        }
    }
}
