#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"


void generate_curriculum_ramp_obstacle(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->num_trials = 1;
    curr->trials = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
    
    curr->trials[0].robot_actions[0] = {Add, RAMP_T, 0, {-353, -509, 75.05}, radians(60)};
    curr->trials[0].robot_actions[1] = {Inaction};
    curr->trials[0].robot_actions[2] = {Inaction};
    curr->trials[0].drop_height = 130.5;
    curr->trials[0].robot_id = 0;

}


#endif
