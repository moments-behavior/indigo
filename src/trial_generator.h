#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

void generate_ramp_orientation_locations(Curriculum *curr) {
    curr->name = "angle_old";

    Trial one_trial;
    one_trial.name = "-29";
    one_trial.ramps[0] = {OFFARENA, ObjectType::Ramp};
    one_trial.ramps[1] = {
        ONARENA, ObjectType::Ramp, {-442.63, -33.202, 75.05}, radians(-29.545)};
    one_trial.ramps[2] = {OFFARENA, ObjectType::Ramp};
    one_trial.obstacles[0] = {OFFARENA, ObjectType::Container};
    one_trial.obstacles[1] = {OFFARENA, ObjectType::Container};
    one_trial.obstacles[2] = {OFFARENA, ObjectType::Container};
    one_trial.balls[0] = {OFFARENA, ObjectType::Ball};
    one_trial.balls[1] = {ONRAMP, ObjectType::Ball, {0, 0, 95.05}};
    one_trial.balls[2] = {OFFARENA, ObjectType::Ball};
    one_trial.give_balls[0] = {ONARENA, ObjectType::GiveBall, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA, ObjectType::GiveBall};
    one_trial.give_balls[2] = {ONARENA, ObjectType::GiveBall, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    initialize_fields_in_curriculum(curr);
}

#endif
