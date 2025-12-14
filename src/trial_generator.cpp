#include "trial_generator.h"
#include "robot_base.h"

void generate_container_task(Curriculum *curr) {
    curr->name = "container";

    Trial one_trial;
    one_trial.name = "0";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {ONARENA, {0, -300, 50}, radians(90)};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.long_containers[0] = {OFFARENA};
    one_trial.long_containers[1] = {OFFARENA};
    one_trial.long_containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONCONTAINER, {0, 0, 200}};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 150}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "1";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {ONARENA, {200, -350, 50}, radians(90)};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.long_containers[0] = {OFFARENA};
    one_trial.long_containers[1] = {OFFARENA};
    one_trial.long_containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONCONTAINER, {0, 0, 200}};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 150}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "2";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.long_containers[0] = {OFFARENA};
    one_trial.long_containers[1] = {
        ONARENA, {-442.63, -33.202, 50}, radians(-29.545)};
    one_trial.long_containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONLONGCONTAINER, {0, 0, 200}};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 150}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "3";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.long_containers[0] = {OFFARENA};
    one_trial.long_containers[1] = {
        ONARENA, {-442.63, 150.202, 50}, radians(0)};
    one_trial.long_containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONLONGCONTAINER, {0, 0, 200}};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 150}};
    curr->exp_curr.push_back(one_trial);
    initialize_fields_in_curriculum(curr);
}

void generate_test_zoffset(Curriculum *curr) {
    curr->name = "z_offset";

    Trial one_trial;
    one_trial.name = "0";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONARENA, {0, -200, 50}};
    one_trial.balls[1] = {ONARENA, {0, 0, 50}};
    one_trial.balls[2] = {ONARENA, {0, 200, 50}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "1";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {ONARENA, {0, -300, 50}, radians(90)};
    one_trial.containers[1] = {ONARENA, {0, 0, 50}, radians(90)};
    one_trial.containers[2] = {ONARENA, {0, 300, 50}, radians(-90)};
    one_trial.balls[0] = {ONARENA, {0, -300, 200}};
    one_trial.balls[1] = {ONARENA, {0, 0, 200}};
    one_trial.balls[2] = {ONARENA, {0, 300, 200}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "2";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {ONARENA, {0, -500, 50}, radians(0)};
    one_trial.ramps[1] = {ONARENA, {0, 0, 50}, radians(0)};
    one_trial.ramps[2] = {ONARENA, {0, 500, 50}, radians(0)};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[1] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[2] = {ONRAMP, {0, 0, 75.05}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "3";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {ONARENA, {0, -500, 50}, radians(60)};
    one_trial.ramps[1] = {ONARENA, {0, 0, 50}, radians(0)};
    one_trial.ramps[2] = {ONARENA, {0, 500, 50}, radians(-60)};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[1] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[2] = {ONRAMP, {0, 0, 75.05}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "4";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {ONARENA, {200, -500, 50}, radians(60)};
    one_trial.ramps[1] = {ONARENA, {-200, 0, 50}, radians(0)};
    one_trial.ramps[2] = {ONARENA, {200, 500, 50}, radians(-60)};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[1] = {ONRAMP, {0, 0, 75.05}};
    one_trial.balls[2] = {ONRAMP, {0, 0, 75.05}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    initialize_fields_in_curriculum(curr);
}

void generate_train_fetch(Curriculum *curr) {
    curr->name = "train_fetch";
    Trial one_trial;
    one_trial.name = "0";
    one_trial.is_close_loop = false;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONARENA, {450, 0, 50}};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);
    initialize_fields_in_curriculum(curr);
}

void generate_old_config(Curriculum *curr) {
    curr->name = "old_config";
    Trial one_trial;
    one_trial.name = "0";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONARENA, {0, 0, 50}};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);
    initialize_fields_in_curriculum(curr);
}

void generate_test_more_objects(Curriculum *curr) {
    curr->name = "more_objects";

    Trial one_trial;
    one_trial.name = "0";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.long_containers[0] = {ONARENA, {0, -400, 50}, radians(90)};
    one_trial.long_obstacles[1] = {ONARENA, {-400, 0, 80}, radians(0)};
    one_trial.long_containers[2] = {ONARENA, {0, 400, 50}, radians(-90)};
    one_trial.balls[0] = {ONARENA, {0, -400, 200}};
    one_trial.balls[2] = {ONARENA, {0, 400, 200}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "1";
    one_trial.is_close_loop = true;
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.long_containers[0] = {ONARENA, {0, -400, 50}, radians(30)};
    one_trial.long_obstacles[1] = {ONARENA, {-400, 0, 80}, radians(0)};
    one_trial.long_containers[2] = {ONARENA, {0, 400, 50}, radians(-30)};
    one_trial.balls[0] = {ONARENA, {0, -400, 200}};
    one_trial.balls[2] = {ONARENA, {0, 400, 200}};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    initialize_fields_in_curriculum(curr);
}
