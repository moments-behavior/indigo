#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

void generate_alternating_ramp_locations(std::vector<Trial>& curr)
{
    Trial one_trial;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(75)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {ONARENA, {0, 309, 180}};
    curr.push_back(one_trial);

    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-75)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {ONARENA, {0, 309, 180}};
    curr.push_back(one_trial);
}


#endif
