#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

// todo: check 
void generate_curriculum_object_state(Curriculum* curr)
{
    // from state of ojbect to automatically decide robot action
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->num_trials = 9;
    curr->trials = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
    curr->t_objs = (TrialOjectStates*)malloc(sizeof(TrialOjectStates) * curr->num_trials);
    
    // one trial
    curr->t_objs[0].ramps[0] = {OFFARENA};
    curr->t_objs[0].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->t_objs[0].ramps[2] = {OFFARENA};

    curr->t_objs[0].obstacles[0] = {OFFARENA};
    curr->t_objs[0].obstacles[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->t_objs[0].obstacles[2] = {OFFARENA};

    curr->t_objs[0].balls[0] = {OFFARENA};
    curr->t_objs[0].balls[1] = {ONRAMP, {0, 0, 130.5}}; 
    curr->t_objs[0].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp
}


void generate_curriculum_ramp_obstacle(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->num_trials = 1;
    curr->trials = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
    
    curr->trials[0].robot_actions[0] = {Inaction};
    curr->trials[0].robot_actions[1] = {Add, RAMP_T, 0, {-353, -509, 75.05}, radians(60)};
    curr->trials[0].robot_actions[2] = {Inaction};
    curr->trials[0].drop_height = 130.5;
    curr->trials[0].robot_id = 1;

    curr->trials[1].robot_actions[0] = {Add, CUBE_T, 0, {103, -509, 50.0}, radians(90)};
    curr->trials[1].robot_actions[1] = {Inaction};
    curr->trials[1].robot_actions[2] = {Inaction};
    curr->trials[1].drop_height = 130.5;
    curr->trials[1].robot_id = 1;


    curr->trials[2].robot_actions[0] = {Replace, CUBE_T, 0, {103, 0, 50.0}, radians(90)};
    curr->trials[2].robot_actions[1] = {Inaction};
    curr->trials[2].robot_actions[2] = {Inaction};
    curr->trials[2].drop_height = 130.5;
    curr->trials[2].robot_id = 0;


    curr->trials[3].robot_actions[0] = {Inaction};
    curr->trials[3].robot_actions[1] = {Remove, CUBE_T, 0};
    curr->trials[3].robot_actions[2] = {Add, CUBE_T, 2, {103, 509, 50.0}, radians(90)};
    curr->trials[3].drop_height = 130.5;
    curr->trials[3].robot_id = 0;


    curr->trials[4].robot_actions[0] = {Replace, RAMP_T, 0, {-353, 509, 75.05}, radians(-60)};
    curr->trials[4].robot_actions[1] = {Inaction};
    curr->trials[4].robot_actions[2] = {Remove, CUBE_T, 2};
    curr->trials[4].drop_height = 130.5;
    curr->trials[4].robot_id = 0;


    curr->trials[5].robot_actions[0] = {Add, CUBE_T, 0, {103, -509, 50.0}, radians(90)};
    curr->trials[5].robot_actions[1] = {Inaction};
    curr->trials[5].robot_actions[2] = {Inaction};
    curr->trials[5].drop_height = 130.5;
    curr->trials[5].robot_id = 1;


    curr->trials[6].robot_actions[0] = {Replace, CUBE_T, 0, {103, 0, 50.0}, radians(90)};
    curr->trials[6].robot_actions[1] = {Inaction};
    curr->trials[6].robot_actions[2] = {Inaction};
    curr->trials[6].drop_height = 130.5;
    curr->trials[6].robot_id = 0;


    curr->trials[7].robot_actions[0] = {Inaction};
    curr->trials[7].robot_actions[1] = {Remove, CUBE_T, 0};
    curr->trials[7].robot_actions[2] = {Add, CUBE_T, 2, {103, 509, 50.0}, radians(90)};
    curr->trials[7].drop_height = 130.5;
    curr->trials[7].robot_id = 0;


    curr->trials[8].robot_actions[0] = {Replace, RAMP_T, 0, {-353, -509, 75.05}, radians(60)};
    curr->trials[8].robot_actions[1] = {Inaction};
    curr->trials[8].robot_actions[2] = {Remove, CUBE_T, 2};
    curr->trials[8].drop_height = 130.5;
    curr->trials[8].robot_id = 0;
}


#endif
