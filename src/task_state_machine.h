#ifndef TASKSTATEMACHINE
#define TASKSTATEMACHINE
#include "network.h"
#include "robot_base.h"
#include "utility.h"
void shuffle(std::vector<int> &arr, int n);
void generate_random_permutation(std::vector<int> &arr, int num_uniq_trials);
void ramp_obstacle_task_state_machine(Curriculum *curriculum,
                                      RobotRig *robot_rig,
                                      ShelterContext *shelter_context,
                                      std::shared_ptr<spdlog::logger> my_logger,
                                      TSQueue<NetCmd> *netq);

#endif
