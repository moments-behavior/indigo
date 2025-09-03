#include "trial_generator.h"

void generate_ramp_orientation_locations(Curriculum *curr) {
    curr->name = "angle_old";

    Trial one_trial;
    one_trial.name = "-29";
    one_trial.mode = CloseLoop;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(-29.545)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    initialize_fields_in_curriculum(curr);
}
