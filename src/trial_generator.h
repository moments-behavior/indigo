#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"

// void generate_alternating_ramp_locations(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(75)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-253, 509, 75.05}, radians(-75)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
// }



// void generate_corner_locations(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.name = "top_left_89";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(89)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_60";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(60)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_30";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(30)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_0";
//     one_trial.ramps[0] = {ONARENA, {-353, -509, 75.05}, radians(0)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_89_obs";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(89)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_60_obs";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(60)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_30_obs";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(30)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_0_obs";
//     one_trial.ramps[0] = {ONARENA, {-353, -509, 75.05}, radians(0)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_90";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(89)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_120";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(120)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_150";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(150)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_180";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(180)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);


//     one_trial.name = "bottom_left_90_obs";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(89)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_120_obs";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(120)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_150_obs";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(150)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "bottom_left_180_obs";
//     one_trial.ramps[0] = {ONARENA, {353, -509, 75.05}, radians(180)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_89";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-89)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_60";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-60)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_30";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-30)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_0";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(0)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_right_minus_89_obs";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-89)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_60_obs";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-60)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_30_obs";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-30)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_0_obs";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(0)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);    

// }


void generate_6_ramp_locations(Curriculum* curr)
{
    curr->name = "6_ramp_locations";

    Trial one_trial;
    one_trial.name = "0";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {ONARENA, {0.0, 597.0, 75.05}, radians(-60.0)};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {ONRAMP, {0, 0, 104.5}};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "1";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {ONARENA, {210.0, 597.0, 75.05}, radians(-120.0)};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {OFFARENA};
    one_trial.balls[2] = {ONRAMP, {0, 0, 104.5}};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {OFFARENA};    
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "2";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-556.0, 0.0, 75.05}, radians(-15.0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 104.5}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};     
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "3";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-556.0, 0.0, 75.05}, radians(15.0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 104.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA};
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};     
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "4";
    one_trial.ramps[0] = {ONARENA, {-253.0, -509.0, 75.05}, radians(90.0)};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {ONRAMP, {0, 0, 104.05}};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {ONARENA, {-350, 0, 180}};
    one_trial.give_balls[2] = {OFFARENA};       
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "5";
    one_trial.ramps[0] = {ONARENA, {153.0, -509.0, 75.05}, radians(110.0)};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {ONRAMP, {0, 0, 104.05}};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {ONARENA, {-350, 0, 180}};
    one_trial.give_balls[2] = {OFFARENA}; 
    curr->exp_curr.push_back(one_trial);

    initialize_fields_in_curriculum(curr);
}


// void generate_4_ramp_locations(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.name = "0";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-500.770, -509, 75.05}, radians(55.0)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 110.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "1";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-500.770, 509, 75.05}, radians(-55.0)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 110.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "2";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-59.086, 335.734, 75.05}, radians(-62.0)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 110.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "3";
//     one_trial.ramps[0] = {ONARENA, {-59.086, -335.734, 75.05}, radians(62.0)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 110.05}};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
// }


// void generate_4_ramp_locations_old(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.name = "0";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-500.770, -509, 75.05}, radians(55.0)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 110.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "1";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-500.770, 509, 75.05}, radians(-55.0)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 110.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "2";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-15.770, 425.832, 75.05}, radians(-128.0)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 110.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "3";
//     one_trial.ramps[0] = {ONARENA, {-15.770, -425.832, 75.05}, radians(128.0)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 110.05}};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
// }


// void generate_obstacle_ramp(std::vector<Trial>& curr)
// {
//     Trial one_trial;

//     one_trial.name = "ramp";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(75)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
    
//     one_trial.name = "obstacle";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-253, -509, 75.05}, radians(75)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {ONARENA, {0, -100, 50}, radians(90)};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
// }


// void generate_simple_ball_drop_locations(std::vector<Trial>& curr)
// {
//     Trial one_trial;

//     one_trial.name = "ball0";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {OFFARENA};
//     curr.push_back(one_trial);
    
//     one_trial.name = "ball1";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {OFFARENA};
//     one_trial.balls[1] = {OFFARENA}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
// }


// void generate_increasing_speed(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-200, -509, 75.05}, radians(91)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {200, 0, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 50.00}}; 
//     one_trial.balls[2] = {ONARENA, {200, 0, 180}};
//     curr.push_back(one_trial);

//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-200, 509, 75.05}, radians(-90)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {200, 0, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 50.00}}; 
//     one_trial.balls[2] = {ONARENA, {200, 0, 180}};
//     curr.push_back(one_trial);

   
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-200, -509, 75.05}, radians(91)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {200, 0, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 100.00}}; 
//     one_trial.balls[2] = {ONARENA, {200, 0, 180}};
//     curr.push_back(one_trial);


//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-200, 509, 75.05}, radians(-90)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {200, 0, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 100.00}}; 
//     one_trial.balls[2] = {ONARENA, {200, 0, 180}};
//     curr.push_back(one_trial);
// }


// void generate_single_ramp_locations(std::vector<Trial>& curr)
// {
//     Trial one_trial;
//     one_trial.name = "-29";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(-29.545)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "-19";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(-19.545)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);
    
//     one_trial.name = "0";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(0)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);


//     one_trial.name = "19";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(19.545)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "29";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(29.545)};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_89";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(89)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_67";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(67)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_left_45";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(45)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_left_23";
//     one_trial.ramps[0] = {ONARENA, {-453, -509, 75.05}, radians(23)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_left_1";
//     one_trial.ramps[0] = {ONARENA, {-353, -509, 75.05}, radians(1)};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {OFFARENA};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONRAMP, {0, 0, 95.05}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONARENA, {0, 309, 180}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_right_minus_89";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-89)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_67";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-67)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_right_minus_45";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-45)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);


//     one_trial.name = "top_right_minus_23";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-23)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);

//     one_trial.name = "top_right_minus_1";
//     one_trial.ramps[0] = {OFFARENA};
//     one_trial.ramps[1] = {OFFARENA};
//     one_trial.ramps[2] = {ONARENA, {-453, 509, 75.05}, radians(-1)};
//     one_trial.obstacles[0] = {OFFARENA};
//     one_trial.obstacles[1] = {OFFARENA};
//     one_trial.obstacles[2] = {OFFARENA};
//     one_trial.balls[0] = {ONARENA, {0, -309, 180}};
//     one_trial.balls[1] = {ONARENA, {-350, 0, 180}}; 
//     one_trial.balls[2] = {ONRAMP, {0, 0, 95.05}};
//     curr.push_back(one_trial);
// }

void generate_movable_box_task(Curriculum* curr)
{
    curr->name = "movable_box";
    
    Trial one_trial;
    one_trial.name = "offset0";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA};
    one_trial.movable_ball = {ONCUBE, {0, 0, 450}}; // offset to the movable cube
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "offset200";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA};
    one_trial.movable_ball = {ONCUBE, {200, 1, 450}}; // offset to the movable cube, only using x axis of xy
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "offset400";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA};
    one_trial.movable_ball = {ONCUBE, {400, 1, 450}}; // offset to the movable cube, only using x axis of xy
    curr->exp_curr.push_back(one_trial);

    initialize_fields_in_curriculum(curr);
}


void generate_container_task(Curriculum* curr)
{
    curr->name = "container";
    
    Trial one_trial;
    one_trial.name = "0";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {ONARENA, {0, -300, 50}, radians(90)};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONCONTAINER, {0, 0, 180}};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "1";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {ONARENA, {200, -350, 50}, radians(90)};
    one_trial.containers[1] = {OFFARENA};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {ONCONTAINER, {0, 0, 180}};
    one_trial.balls[1] = {OFFARENA}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "2";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {ONARENA, {-442.63, -33.202, 50}, radians(-29.545)};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONCONTAINER, {0, 0, 180}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "3";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {OFFARENA};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.containers[0] = {OFFARENA};
    one_trial.containers[1] = {ONARENA, {-442.63, 150.202, 50}, radians(0)};
    one_trial.containers[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONCONTAINER, {0, 0, 180}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    initialize_fields_in_curriculum(curr);
}

void generate_ramp_orientation_locations(Curriculum* curr)
{
    curr->name = "angle_old";

    Trial one_trial;
    one_trial.name = "-29";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(-29.545)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "-19";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(-19.545)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    
    one_trial.name = "0";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "19";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(19.545)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "29";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-442.63, -33.202, 75.05}, radians(29.545)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95.05}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {ONARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {ONARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    
    initialize_fields_in_curriculum(curr);
}


void generate_ramp_resolution_test(Curriculum* curr)
{
    curr->name = "resolution_test";

    Trial one_trial;
    one_trial.name = "0_100";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 100}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_95";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_90";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 90}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_85";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 85}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_80";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 80}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_75";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 75}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_70";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 70}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_65";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 65}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_60";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 60}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_55";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 55}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_50";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 50}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_45";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 45}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_40";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 40}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "0_35";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 35}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0_30";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 30}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "0";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(0)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "-5";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-5)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    
    one_trial.name = "5";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(5)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "-10";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-10)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    
    one_trial.name = "10";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(10)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "-15";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-15)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "15";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(15)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "-20";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-20)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "20";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(20)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "-25";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-25)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "25";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(25)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);


    one_trial.name = "-30";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(-30)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);

    one_trial.name = "30";
    one_trial.ramps[0] = {OFFARENA};
    one_trial.ramps[1] = {ONARENA, {-600, 0, 75.05}, radians(30)};
    one_trial.ramps[2] = {OFFARENA};
    one_trial.obstacles[0] = {OFFARENA};
    one_trial.obstacles[1] = {OFFARENA};
    one_trial.obstacles[2] = {OFFARENA};
    one_trial.balls[0] = {OFFARENA};
    one_trial.balls[1] = {ONRAMP, {0, 0, 95}}; 
    one_trial.balls[2] = {OFFARENA};
    one_trial.give_balls[0] = {OFFARENA, {0, -309, 180}};
    one_trial.give_balls[1] = {OFFARENA}; 
    one_trial.give_balls[2] = {OFFARENA, {0, 309, 180}};
    curr->exp_curr.push_back(one_trial);
    
    
    initialize_fields_in_curriculum(curr);
}



#endif
