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

    for (int t_idx=0; t_idx<5; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 180}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}}; // for failed exp
    }

    for (int t_idx=5; t_idx<10; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {ONARENA, {350, 0, 50}, radians(-90)};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 180}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}}; // for failed exp
    }

    for (int t_idx=10; t_idx<15; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {ONARENA, {150, 0, 50}, radians(-90)};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 180}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}}; // for failed exp
    }

    for (int t_idx=15; t_idx<20; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {ONARENA, {-50, 0, 50}, radians(-90)};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 180}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}}; // for failed exp
    }

    curr->num_trials = 20;

    // t_idx = 0;
    // curr->trials[t_idx].ramps[0] = {OFFARENA};
    // curr->trials[t_idx].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {OFFARENA};
    // curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    // curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 85.05}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp

    // t_idx = 1;
    // curr->trials[t_idx].ramps[0] = {OFFARENA};
    // curr->trials[t_idx].ramps[1] = {ONARENA, {-353, 509, 75.05}, radians(-60)};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {OFFARENA};
    // curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    // curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 85.05}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp

    // t_idx = 2;
    // curr->trials[t_idx].ramps[0] = {OFFARENA};
    // curr->trials[t_idx].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {OFFARENA};
    // curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; // for failed exp 
    // curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 85.05}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; // for failed exp


    // t_idx = 3;
    // curr->trials[t_idx].ramps[0] = {OFFARENA};
    // curr->trials[t_idx].ramps[1] = {ONARENA, {-353, -509, 75.05}, radians(60)};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {ONARENA, {203, 509, 50}, radians(-90)};
    // curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; 
    // curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 85.05}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}};

    // t_idx = 4;
    // curr->trials[t_idx].ramps[0] = {OFFARENA};
    // curr->trials[t_idx].ramps[1] = {ONARENA, {-353, 509, 75.05}, radians(-60)};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {OFFARENA};
    // curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 200}}; 
    // curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 85.05}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}};

    // t_idx = 5;
    // curr->trials[t_idx].ramps[0] = {ONARENA, {503, -400, 75.05}, radians(120)};
    // curr->trials[t_idx].ramps[1] = {OFFARENA};
    // curr->trials[t_idx].ramps[2] = {OFFARENA};
    // curr->trials[t_idx].obstacles[0] = {OFFARENA};
    // curr->trials[t_idx].obstacles[1] = {OFFARENA};
    // curr->trials[t_idx].obstacles[2] = {OFFARENA};
    // curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 85.05}};
    // curr->trials[t_idx].balls[1] = {ONARENA, {-309, 0, 200}}; 
    // curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 200}}; 
}


void generate_two_ramp_exp(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * 100);

    int num_repeats = 1;
    int start_idx = 0;
    int end_idx = start_idx + num_repeats;

    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {400, -500, 75.05}, radians(120)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {400, 500, 75.05}, radians(-120)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMPFAKE, {0, 0, 100.05}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {400, -500, 75.05}, radians(120)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {400, 500, 75.05}, radians(-120)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMPFAKE, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMP, {0, 0, 100.05}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {0, -500, 75.05}, radians(60)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {0, 500, 75.05}, radians(-60)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMPFAKE, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMP, {0, 0, 100.05}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {0, -500, 75.05}, radians(60)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {0, 500, 75.05}, radians(-60)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMPFAKE, {0, 0, 100.05}};
    }
    curr->num_trials = end_idx;


    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-300, -500, 75.05}, radians(60)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {-300, 500, 75.05}, radians(-60)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMPFAKE, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMP, {0, 0, 100.05}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {ONARENA, {-300, -500, 75.05}, radians(60)};
        curr->trials[t_idx].ramps[1] = {OFFARENA};
        curr->trials[t_idx].ramps[2] = {ONARENA, {-300, 500, 75.05}, radians(-60)};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONRAMP, {0, 0, 100.05}};
        curr->trials[t_idx].balls[1] = {ONARENA, {-300, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONRAMPFAKE, {0, 0, 100.05}};
    }
    curr->num_trials = end_idx;

}

void generate_alternating_ramp_locations(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "alternate", 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * 100);
    int num_repeats = 25;
    int start_idx = 0;
    int end_idx = start_idx + num_repeats;

    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(75)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 95.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-75)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 95.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }
    curr->num_trials = end_idx;
}


void generate_curriculum_object_state_pangpang(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * 100);

    int num_repeats = 5;
    int start_idx = 0;
    int end_idx = start_idx + num_repeats;

    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {350, -100, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {150, -100, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {-50, -100, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -309, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 100.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 309, 180}};
    }
    curr->num_trials = end_idx;
}


void generate_curriculum_object_state_xiaoxiao(Curriculum* curr)
{
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, "obstacle", 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * 100);

    int num_repeats = 5;
    int start_idx = 0;
    int end_idx = start_idx + num_repeats;

    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {OFFARENA};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {350, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {150, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {-50, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {350, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }


    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {150, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    start_idx += num_repeats;
    end_idx = start_idx + num_repeats;
    for (int t_idx=start_idx; t_idx<end_idx; t_idx++) {
        curr->trials[t_idx].ramps[0] = {OFFARENA};
        curr->trials[t_idx].ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-90)};
        curr->trials[t_idx].ramps[2] = {OFFARENA};
        curr->trials[t_idx].obstacles[0] = {ONARENA, {-50, 0, 50}, radians(90)};
        curr->trials[t_idx].obstacles[1] = {OFFARENA};
        curr->trials[t_idx].obstacles[2] = {OFFARENA};
        curr->trials[t_idx].balls[0] = {ONARENA, {0, -209, 180}};
        curr->trials[t_idx].balls[1] = {ONRAMP, {0, 0, 115.05}}; 
        curr->trials[t_idx].balls[2] = {ONARENA, {0, 209, 180}};
    }

    curr->num_trials = end_idx;
}

#endif
