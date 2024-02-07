#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

// todo: check 
void generate_curriculum_object_state(Curriculum* curr)
{
    // from state of ojbect to automatically decide robot action
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->num_trials = 4;
    curr->trials = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
    
    curr->trials[0].ramps[0] = {OFFARENA};
    curr->trials[0].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->trials[0].ramps[2] = {OFFARENA};
    curr->trials[0].obstacles[0] = {OFFARENA};
    curr->trials[0].obstacles[1] = {OFFARENA};
    curr->trials[0].obstacles[2] = {OFFARENA};
    curr->trials[0].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    curr->trials[0].balls[1] = {ONRAMP, {0, 0, 130.5}}; 
    curr->trials[0].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp

    // add obstacle 
    curr->trials[1].ramps[0] = {OFFARENA};
    curr->trials[1].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    curr->trials[1].ramps[2] = {OFFARENA};
    curr->trials[1].obstacles[0] = {ONARENA, {103, -509, 50}, radians(90)};
    curr->trials[1].obstacles[1] = {OFFARENA};
    curr->trials[1].obstacles[2] = {OFFARENA};
    curr->trials[1].balls[0] = {ONARENA, {0, -309, 200}}; 
    curr->trials[1].balls[1] = {ONRAMP, {0, 0, 130.5}}; 
    curr->trials[1].balls[2] = {ONARENA, {0, 309, 200}};

    curr->trials[2].ramps[0] = {OFFARENA};
    curr->trials[2].ramps[1] = {ONARENA, {-353, 509, 75.05}, radians(-60)};
    curr->trials[2].ramps[2] = {OFFARENA};
    curr->trials[2].obstacles[0] = {OFFARENA};
    curr->trials[2].obstacles[1] = {OFFARENA};
    curr->trials[2].obstacles[2] = {OFFARENA};
    curr->trials[2].balls[0] = {ONARENA, {0, -309, 200}}; 
    curr->trials[2].balls[1] = {ONRAMP, {0, 0, 130.5}}; 
    curr->trials[2].balls[2] = {ONARENA, {0, 309, 200}};

    curr->trials[3].ramps[0] = {ONARENA, {503, -400, 75.05}, radians(120)};
    curr->trials[3].ramps[1] = {OFFARENA};
    curr->trials[3].ramps[2] = {OFFARENA};
    curr->trials[3].obstacles[0] = {OFFARENA};
    curr->trials[3].obstacles[1] = {OFFARENA};
    curr->trials[3].obstacles[2] = {OFFARENA};
    curr->trials[3].balls[0] = {ONRAMP, {0, 0, 130.5}};
    curr->trials[3].balls[1] = {ONARENA, {-309, 0, 200}}; 
    curr->trials[3].balls[2] = {ONARENA, {0, 309, 200}}; 
}

#endif
