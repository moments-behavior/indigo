#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

// todo: check 
void generate_curriculum_object_state(Curriculum* curr)
{
    // from state of ojbect to automatically decide robot action
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * 100);

    int t_idx = 0;
    curr->trials[t_idx].ramps[0] = {OFFARENA};
    curr->trials[t_idx].ramps[1] = {OFFARENA};
    curr->trials[t_idx].ramps[2] =  {ONARENA, {0, 597.0, 75.05}, radians(-60)};;
    curr->trials[t_idx].obstacles[0] = {OFFARENA};
    curr->trials[t_idx].obstacles[1] = {OFFARENA};
    curr->trials[t_idx].obstacles[2] = {OFFARENA};
    curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    curr->trials[t_idx].balls[1] = {ONARENA, {0, 309, 200}}; // for failed exp
    curr->trials[t_idx].balls[2] = {ONRAMP, {0, 0, 75.05}};  


    t_idx = 1;
    curr->trials[t_idx].ramps[0] = {OFFARENA};
    curr->trials[t_idx].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->trials[t_idx].ramps[2] = {OFFARENA};
    curr->trials[t_idx].obstacles[0] = {OFFARENA};
    curr->trials[t_idx].obstacles[1] = {OFFARENA};
    curr->trials[t_idx].obstacles[2] = {OFFARENA};
    curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 75.05}}; 
    curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp

    t_idx = 2;
    curr->trials[t_idx].ramps[0] = {OFFARENA};
    curr->trials[t_idx].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->trials[t_idx].ramps[2] = {OFFARENA};
    curr->trials[t_idx].obstacles[0] = {ONARENA, {103, -509, 50}, radians(90)};
    curr->trials[t_idx].obstacles[1] = {OFFARENA};
    curr->trials[t_idx].obstacles[2] = {OFFARENA};
    curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; 
    curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 75.05}}; 
    curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}};

    t_idx = 3;
    curr->trials[t_idx].ramps[0] = {OFFARENA};
    curr->trials[t_idx].ramps[1] = {ONARENA, {-353, 509, 75.05}, radians(-60)};
    curr->trials[t_idx].ramps[2] = {OFFARENA};
    curr->trials[t_idx].obstacles[0] = {OFFARENA};
    curr->trials[t_idx].obstacles[1] = {OFFARENA};
    curr->trials[t_idx].obstacles[2] = {OFFARENA};
    curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; 
    curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 75.05}}; 
    curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}};

    t_idx = 4;
    curr->trials[t_idx].ramps[0] = {ONARENA, {503, -400, 75.05}, radians(120)};
    curr->trials[t_idx].ramps[1] = {OFFARENA};
    curr->trials[t_idx].ramps[2] = {OFFARENA};
    curr->trials[t_idx].obstacles[0] = {OFFARENA};
    curr->trials[t_idx].obstacles[1] = {OFFARENA};
    curr->trials[t_idx].obstacles[2] = {OFFARENA};
    curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 75.05}};
    curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 200}}; 
    curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; 

    curr->num_trials = t_idx + 1;

}

#endif
