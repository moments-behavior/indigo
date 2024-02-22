#ifndef ROBOTBASE
#define ROBOTBASE
#include "robot_control.h"
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;
#include <pthread.h> 
#include <random>

// transformation for robot w.r.t rig and vice versa
struct RobotTransforms
{
    mat3 rotmat_base_wrt_rig;
    vec3 tvec_base_wrt_rig;         // meter
    mat3 rotmat_rig_wrt_base;
    vec3 tvec_rig_wrt_base;         // meter
};

struct RobotPoseInfo{
    f32  joint_position[7]{0};  //last one for the gripper
    f32  tcp_wrt_base[6]{0};
    f32  tcp_wrt_rig[6]{0};
    f32  tcp_wrt_rig_pick[6]{0};
    f32  tcp_wrt_rig_place[6]{0};
};

// core structures for robot control
struct RobotData 
{
    char* name;
    char* ip;
    char* offline_ip;
    mat3 rotation_matrix;
    vec3 tvec;
    RobotTransforms transforms;
    ControlState control_state;
    bool sync_virtual_robot;
    TSQueue<int>* queue;
    std::thread* thread;
    RobotPoseInfo current_robot_pose_info;
    RobotPoseInfo target_robot_pose_info;

};


// contain all the object tcp states
struct RobotTCP
{
    vec3 ramp_tcp;
    f32 ramp_rz;
    vec3 ball_tcp;
};

struct RobotDashboard
{
    char* name;
    char* ip;
    char* offline_ip;
    int port;
    int offline_port;
    DashboardClient* client;
    DashboardClient* offline_client;
    bool is_connected;
    bool is_connected_offline;
    bool sync_virtual_robot;
};

enum BallState
{
    OnArena = 1,
    OnRobot = 2
};

struct Ball
{
    BallState state;
    u32 index = 0; 
    vec3 rig_position = {0.0, 0.0, 0.02};
    bool mocap = false;
    int robot_id;
    int mju_id;
    float initial_pose[7];
};

struct RobotRig
{
    u32 num_robots;
    RobotData* robots;
    u32 num_dashboards;
    RobotDashboard* dashboards;
};


enum ExpState
{
    ST_IDLE,
    ST_HW_READY,
    ST_TRIAL_READY, 
    ST_BALL_PLACED,
    ST_ANIMAL_OUT,
    ST_ANIMAL_IN,
    ST_BALL_RETRIEVED,
    ST_EXIT,


};

enum ExpEvents
{
    EVT_WAIT4CMD,
    EVT_START_SESSION,
    EVT_END_SESSION,
    EVT_READY_HW,
    EVT_GRAB_BALLS,
    EVT_SETUP_NEW_SCENE,
    EVT_SETUP_EASY_SCENE,
    EVT_CLEAR_CURRENT_SCENE,
    EVT_OPEN_DOOR,
    EVT_CLOSE_DOOR,
    EVT_GIVE_REWARD,
    
};

struct TrialData
{
    bool activate = false;
    ExpState state = ST_IDLE;
    ExpEvents event = EVT_WAIT4CMD;
    int which_trial = -1;
    int count_succ = 0;
    int count_fail = 0;
    std::thread* thread;
};

struct Trial 
{    
    int robot_id = -1;
    int prev_robot_id = -1;
    vec2 ball_pos;    
};

struct Curriculum
{
    char* name;
    Trial* trial; 
    int* trial_indices;   
    int num_trials;
    int num_angles;
    int* angles;
    int* angle_list;
    f32* ball_x_source;
    f32* ball_y_source;
    int* robot_id_source;
    
};

struct Experiment
{
    int trial;
    int robot_id;
    int prev_robot_id;
    f32 radius = 0.0;
    f32 x_shift = 0.0;
    vec2 ball ;
    vec2 easy_pos;
    char* info;

};

// **************************************************
// ROBOT MOTION FUNCTIONS
// **************************************************

vec3 point_base2rig(RobotTransforms* tf, vec3 point)
{
    return (tf->rotmat_base_wrt_rig * point + tf->tvec_base_wrt_rig);
}

vec3 point_rig2base(RobotTransforms* tf, vec3 point)
{
    return (tf->rotmat_rig_wrt_base * point + tf->tvec_rig_wrt_base);
}

// **************************************************
// INITIALIZATION FUNCTIONS
// **************************************************
void initialize_robot(RobotData* robot, const char* name , const char* ip, const char* offline_ip) 
{
    robot->name = (char*) malloc(32 * sizeof(char));
    strncpy(robot->name, name, 32);

    robot->ip = (char*) malloc(64 * sizeof(char));
    strncpy(robot->ip, ip, 64);

    robot->offline_ip = (char*) malloc(64 * sizeof(char));
    strncpy(robot->offline_ip, offline_ip, 64);

    robot->control_state.activate = false;
    robot->control_state.offline_mode = false;
    robot->control_state.stop = false;
    robot->control_state.jogging = false;
    robot->sync_virtual_robot = true;
  } 

void initialize_dashboard(RobotDashboard* dashboard, const char* name , const char* ip, const int port, const char* offline_ip, const int offline_port) 
{

    dashboard->name = (char*) malloc(32 * sizeof(char));
    strncpy(dashboard->name, name, 32);

    dashboard->port = port;
    dashboard->offline_port = offline_port;

    dashboard->ip = (char*) malloc(64 * sizeof(char));
    strncpy(dashboard->ip, ip, 64);

    dashboard->offline_ip = (char*) malloc(64 * sizeof(char));
    strncpy(dashboard->offline_ip, offline_ip, 64);

    dashboard->is_connected = false;
    dashboard->is_connected_offline = false;

    dashboard->sync_virtual_robot = true;

    dashboard->client = new DashboardClient(dashboard->ip, dashboard->port, false);
    dashboard->offline_client = new DashboardClient(dashboard->offline_ip, dashboard->offline_port, false);


    // connect to dashboard
    std::cout << "connecting to " << dashboard->name << "'s virtual dash" << std::endl;
    dashboard->offline_client->connect();
    if(dashboard->offline_client->isConnected())
    {
        dashboard->is_connected_offline = true;
        std::cout << "connected to " << dashboard->name << "'s virtual dash" << std::endl;
    }
    else
    {
        dashboard->is_connected_offline = false;
        std::cerr << "cannot connect to " << dashboard->name << "'s virtual dash" << std::endl;
    }
    
    // if dash is in remote control mode
    if(dashboard->offline_client->isInRemoteControl())
    {
        // reset sequence -- may not need all of this!
        std::cout << "for "<< dashboard->name << " (virtual) : close popup's, unlock stops, power on, release brakes" << std::endl;
        dashboard->offline_client->closeSafetyPopup();
        dashboard->offline_client->unlockProtectiveStop();
        dashboard->offline_client->powerOn();
        dashboard->offline_client->brakeRelease();
        std::cout << dashboard->name << " (virtual) is ready to be activated " << std::endl;

    }

} 

void initialize_robot_rig_2w330(RobotRig* robot_rig)
{
    // setup dashboards
    robot_rig->num_dashboards = 2;
    robot_rig->dashboards = (RobotDashboard *)malloc(sizeof(RobotDashboard) * robot_rig->num_dashboards);

    initialize_dashboard(&robot_rig->dashboards[0],"dan", "192.168.1.50",29999, "192.168.56.101", 29999);
    initialize_dashboard(&robot_rig->dashboards[1],"ima", "192.168.1.51",29999, "192.168.56.102", 29999);

    // setup robots
    robot_rig->num_robots = 2;
    robot_rig->robots     = (RobotData *)malloc(sizeof(RobotData) * robot_rig->num_robots);
    
    initialize_robot(&robot_rig->robots[0], "dan", "192.168.1.50", "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "ima", "192.168.1.51", "192.168.56.102");

}

void initialize_one_ball(Ball* ball, mj_context* mj_c, int robot_id, int offset_for_ball_id)
{
    ball->state = OnArena;
    ball->mocap = false;
    ball->mju_id =  robot_id* 7 + offset_for_ball_id;
    ball->robot_id = robot_id;
    for (int i = 0; i < 7; i++) {
        ball->initial_pose[i] = mj_c->d->qpos[ball->mju_id + i];
    }
}

void initialize_balls(Ball* balls, mj_context* mj_c)
{
    int offset_for_ball_id = mj_name2id(mj_c->m, mjOBJ_BODY, "ball_0");
    for (int i=0; i < 3; i++) {
        initialize_one_ball(&balls[i], mj_c, i, offset_for_ball_id);
    }
}

void trial_update_mj_balls(Ball* balls, mj_context* mj_c)
{
    for (int i=0; i < 3; i++) {
        if (balls[i].state == OnArena) {
            mjtNum new_ball_pos[3] = {balls[i].rig_position.x / 1000, balls[i].rig_position.y / 1000, balls[i].rig_position.z / 1000};
            mjtNum new_ball_quat[4] = {1, 0, 0, 0};
            mjtNum pose_new_ball[7] = {new_ball_pos[0], new_ball_pos[1], new_ball_pos[2], new_ball_quat[0], new_ball_quat[1], new_ball_quat[2], new_ball_quat[3]};
            mju_copy(&mj_c->d->qpos[balls[i].mju_id], pose_new_ball, 7);
        } else {
            mjtNum pose_new_ball[7];
            for (int j = 0; j < 7; j++) {
                pose_new_ball[j] = balls[i].initial_pose[j];
            }
            mju_copy(&mj_c->d->qpos[balls[i].mju_id], pose_new_ball, 7);
        }
    }
}

// **************************************************
// LOAD and PARSE INPUT JSON FILES
// **************************************************

// helper function for json parsing (function below)
std::vector<std::string> string_split(std::string s, std::string delimiter) {
    size_t pos_start = 0, pos_end, delim_len = delimiter.length();
    std::string token;
    std::vector<std::string> res;

    while ((pos_end = s.find(delimiter, pos_start)) != std::string::npos) {
        token = s.substr (pos_start, pos_end - pos_start);
        pos_start = pos_end + delim_len;
        res.push_back (token);
    }

    res.push_back (s.substr (pos_start));
    return res;
}

// parse curriculum json file
void load_run2edge(std::string file_name, Curriculum* curr)
{
    std::ifstream f(file_name);
    json curriculum_json = json::parse(f);
    curr->num_trials = curriculum_json["trial_list"].size();
    curr->num_angles = curriculum_json["angles"].size();
    
    // allocate memory to hold trials 
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, file_name.c_str(), 100);
    curr->trial = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
    curr->trial_indices = (int*)malloc(sizeof(int) * curr->num_trials);    
    curr->ball_x_source = (f32*)malloc(sizeof(f32) * curr->num_angles);
    curr->ball_y_source = (f32*)malloc(sizeof(f32) * curr->num_angles);
    curr->robot_id_source = (int*)malloc(sizeof(int) * curr->num_angles);
    curr->angles = (int*)malloc(sizeof(int) * curr->num_angles);
    curr->angle_list = (int*)malloc(sizeof(int) * curr->num_trials);

    for (int i = 0; i< curr->num_angles; i++) 
    {
        curr->angles[i] = curriculum_json["angles"][i];
        curr->ball_x_source[i] = curriculum_json["ball_x"][i];
        curr->ball_y_source[i] = curriculum_json["ball_y"][i];
        curr->robot_id_source[i] = curriculum_json["robot_id"][i];
    }

    for (int i = 0; i < curr->num_trials; i++) 
    {
        curr->trial_indices[i] = curriculum_json["trial_list"][i];
        curr->trial[i].ball_pos.x   = curr->ball_x_source[curr->trial_indices[i]%curr->num_angles];
        curr->trial[i].ball_pos.y   = curr->ball_y_source[curr->trial_indices[i]%curr->num_angles];
        curr->trial[i].robot_id     = curr->robot_id_source[curr->trial_indices[i]%curr->num_angles];
        
        if(i>0)
        {
            curr->trial[i].prev_robot_id = curr->trial[i-1].robot_id;
        }
        else
        {
            curr->trial[i].prev_robot_id = -1;
        }
        curr->angle_list[i]= curr->angles[curr->trial_indices[i]%curr->num_angles];
        std::cout << "trial " << i << " angle: " << curr->angle_list[i] << ", robot:" << curr->trial[i].robot_id << std::endl;
    }

    
}

// parse json with robot rig geometry
void load_robot_configs(RobotRig* robot_rig, const char* folder_name)
{
    std::vector<std::string> robot_config_files;
    std::vector<std::string> robot_names;

    for (const auto &entry : std::filesystem::directory_iterator(folder_name))
    {
        robot_config_files.push_back(entry.path().string());
    }

    for (auto &robot : robot_config_files) {
        // get the serial number
        std::string delimiter = "/";
        std::vector<std::string> tokenized_path = string_split(robot, delimiter);
        robot_names.push_back(tokenized_path.back());
    }
    
    for (int i=0; i < robot_rig->num_robots; i++)
    {    
        std::string which_robot = robot_rig->robots[i].name;
        auto it = std::find(robot_names.begin(), robot_names.end(),  which_robot + ".json");
        if (it != robot_names.end()) {
            auto config_idx = std::distance(robot_names.begin(), it);
            std::cout << "Load robot json file: " << robot_config_files[config_idx] << std::endl;
        
            // read transforms of base w.r.t rig from json
            std::ifstream f(robot_config_files[config_idx]);
            json robot_json = json::parse(f);
            for (u32 j=0; j<3; j++) 
            { // column first
                for (u32 k=0; k<3; k++) 
                {
                    robot_rig->robots[i].transforms.rotmat_base_wrt_rig.elements[j][k] = robot_json["rotmat_base_wrt_rig"][j][k];
                }
            }            
            robot_rig->robots[i].transforms.tvec_base_wrt_rig.x = robot_json["tvec_base_wrt_rig"][0];
            robot_rig->robots[i].transforms.tvec_base_wrt_rig.y = robot_json["tvec_base_wrt_rig"][1];
            robot_rig->robots[i].transforms.tvec_base_wrt_rig.z = robot_json["tvec_base_wrt_rig"][2];
            robot_rig->robots[i].transforms.tvec_base_wrt_rig   = robot_rig->robots[i].transforms.tvec_base_wrt_rig * 0.001f; // convert to meter

            // compute inverse transforms-- i.e, rig w.r.t base
            robot_rig->robots[i].transforms.rotmat_rig_wrt_base    =  transpose(robot_rig->robots[i].transforms.rotmat_base_wrt_rig);
            robot_rig->robots[i].transforms.tvec_rig_wrt_base      =  transpose(robot_rig->robots[i].transforms.rotmat_base_wrt_rig)*robot_rig->robots[i].transforms.tvec_base_wrt_rig*(-1.0f);
        }
    }
}


// **************************************************
// ENUM 2 STRING conversions
// **************************************************

const char* get_state_name(enum ExpState state)
{
    switch (state)
    {
        case ST_IDLE: return "ST_IDLE";
        case ST_HW_READY: return "ST_HW_READY";
        case ST_TRIAL_READY: return "ST_TRIAL_READY";
        case ST_BALL_PLACED: return "ST_BALL_PLACED";
        case ST_ANIMAL_OUT: return "ST_ANIMAL_OUT";
        case ST_ANIMAL_IN: return "ST_ANIMAL_IN";
        case ST_BALL_RETRIEVED: return "ST_BALL_RETRIEVED";
        case ST_EXIT: return "ST_EXIT";
        default: return "ST_UNKNOWN";
    }
}

const char* get_event_name(enum ExpEvents event)
{
    switch (event)
    {
        case EVT_WAIT4CMD: return "EVT_WAIT4CMD";
        case EVT_START_SESSION: return "EVT_START_SESSION";
        case EVT_END_SESSION: return "EVT_END_SESSION";
        case EVT_READY_HW: return "EVT_READY_HW";
        case EVT_GRAB_BALLS: return "EVT_GRAB_BALLS";
        case EVT_SETUP_NEW_SCENE: return "EVT_SETUP_NEW_SCENE";
        case EVT_SETUP_EASY_SCENE: return "EVT_SETUP_EASY_SCENE";
        case EVT_CLEAR_CURRENT_SCENE: return "EVT_CLEAR_CURRENT_SCENE";
        case EVT_OPEN_DOOR: return "EVT_OPEN_DOOR";
        case EVT_CLOSE_DOOR: return "EVT_CLOSE_DOOR";
        case EVT_GIVE_REWARD: return "EVT_GIVE_REWARD";
        default: return "EVT_UNKNOWN";

    }
} 




#endif
