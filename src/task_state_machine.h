#ifndef TASKSTATEMACHINE
#define TASKSTATEMACHINE
#include "robot_base.h"
#include "robot_thread.h"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/spdlog.h"
#include "utility.h"
void shuffle(std::vector<int> &arr, int n);
void generate_random_permutation(std::vector<int> &arr, int num_uniq_trials);
void ramp_obstacle_task_state_machine(
    Curriculum *curriculum, RobotRig *robot_rig,
    ShelterContext *shelter_context, std::shared_ptr<spdlog::logger> my_logger);
#endif
