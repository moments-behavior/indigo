#ifndef ROBOTBASE
#define ROBOTBASE
#include "robot_control.h"
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;
#include <pthread.h> 
#include <random>

// DS for coordinate transforms
struct RobotTransforms
{
    mat3 rotmat_base_wrt_rig;
    vec3 tvec_base_wrt_rig;         // meter
    mat3 rotmat_rig_wrt_base;
    vec3 tvec_rig_wrt_base;         // meter
};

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
    bool offline_mode;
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

struct Trial 
{
    int robot_id;
    vec3 ball_xy;
};


enum TrialState
{
    TR_IDLE,
    TR_START_NEW,
    TR_WAIT_SETUP,
    TR_WAIT_BALL_TRIGGER,
    TR_BALL_DROP,
    TR_WAIT_RAT_FETCH_S,
    TR_WAIT_RAT_FETCH_F,
    TR_GIVE_BALL,
    TR_EXIT
};

struct TrialData
{
    bool activate = false;
    TrialState state = TR_IDLE;
    int which_trial = -1;
    int count_succ = 0;
    int count_fail = 0;
    std::thread* thread;
};

struct Curriculum
{
    char* name;
    Trial* trials; 
    int* trial_indices;   
    int num_trials;
    int num_angles;
    int* angles;
    int* angle_list;
    f32* ball_x_source;
    f32* ball_y_source;
    int* robot_id_source;

    int current_trial_idx = 0;
    int current_robot_idx = -1;
    int prev_robot_idx = -1;
};


// phase out the coordinate transfer and its inverse
vec3 coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord)
{
    return (rotation_matrix * coord + tv);
}
vec3 inverse_coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord)
{
    // get inverse transfer
    mat3 inverse_r_matrix = transpose(rotation_matrix);
    vec3 inverse_tv = inverse_r_matrix * tv * (-1.0f);
    return (inverse_r_matrix * coord + inverse_tv);
}

vec3 point_base2rig(RobotTransforms* tf, vec3 point)
{
    return (tf->rotmat_base_wrt_rig * point + tf->tvec_base_wrt_rig);
}

vec3 point_rig2base(RobotTransforms* tf, vec3 point)
{
    return (tf->rotmat_rig_wrt_base * point + tf->tvec_rig_wrt_base);
}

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

void initialize_robot_rig_2c349(RobotRig* robot_rig)
{
    robot_rig->num_robots = 3;
    robot_rig->robots = (RobotData *)malloc(sizeof(RobotData) * robot_rig->num_robots);
    initialize_robot(&robot_rig->robots[0], "bumblebee", "192.168.20.30", "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "optimus", "192.168.20.31", "192.168.56.102");
    initialize_robot(&robot_rig->robots[2], "grimlock", "192.168.20.32", "192.168.56.103");
}

void initialize_dashboard(RobotDashboard* dashboard, const char* name , const char* ip, const int port, const char* offline_ip, const int offline_port) 
{

    dashboard->offline_mode = false;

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

} 


void initialize_robot_rig_2w330(RobotRig* robot_rig)
{
    // setup dashboards
    robot_rig->num_dashboards = 2;
    robot_rig->dashboards = (RobotDashboard *)malloc(sizeof(RobotDashboard) * robot_rig->num_dashboards);

    initialize_dashboard(&robot_rig->dashboards[0],"dan", "192.168.1.50",29999, "192.168.56.101",29999);
    initialize_dashboard(&robot_rig->dashboards[1],"ima", "192.168.1.51",29999, "192.168.56.102", 29999);

    // setup robots
    robot_rig->num_robots = 2;
    robot_rig->robots     = (RobotData *)malloc(sizeof(RobotData) * robot_rig->num_robots);
    
    initialize_robot(&robot_rig->robots[0], "dan", "192.168.1.50", "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "ima", "192.168.1.51", "192.168.56.102");

}


    
// void initialize_one_ramp(Ramp* ramp, mj_context* mj_c, int robot_id, int ramp_offset) 
// {
//     ramp->state = OnFloor;
//     ramp->mocap = false;
//     ramp->mju_id =  robot_id* 7 + ramp_offset;
//     ramp->robot_id = robot_id;
//     for (int i = 0; i < 7; i++) {
//         ramp->initial_pose[i] = mj_c->d->qpos[ramp->mju_id + i];
//     }
// }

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

// int get_ramp_mj_offset(mj_context* mj_c, std::string start_ramp_name)
// {
//     return mj_name2id(mj_c->m, mjOBJ_JOINT, start_ramp_name.c_str());
// }

// void initialize_three_ramps(Ramp* ramps, mj_context* mj_c)
// {
//     int ramp_offset = get_ramp_mj_offset(mj_c, "wedge_jnt_b");

//     initialize_one_ramp(&ramps[0], mj_c, 0, ramp_offset);
//     initialize_one_ramp(&ramps[1], mj_c, 1, ramp_offset);
//     initialize_one_ramp(&ramps[2], mj_c, 2, ramp_offset);       
// }


void load_run2edge(std::string file_name, Curriculum* curr)
{
    std::ifstream f(file_name);
    json curriculum_json = json::parse(f);
    curr->num_trials = curriculum_json["trial_list"].size();
    curr->num_angles = curriculum_json["angles"].size();
    
    // allocate memory to hold trials 
    curr->name = (char*) malloc(100 * sizeof(char));
    strncpy(curr->name, file_name.c_str(), 100);
    curr->trials = (Trial*)malloc(sizeof(Trial) * curr->num_trials);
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

        curr->trials[i].ball_xy.x   = curr->ball_x_source[curr->trial_indices[i]%curr->num_angles];
        curr->trials[i].ball_xy.y   = curr->ball_y_source[curr->trial_indices[i]%curr->num_angles];
        curr->trials[i].ball_xy.z   = 0;
        curr->trials[i].robot_id    = curr->robot_id_source[curr->trial_indices[i]%curr->num_angles];
        curr->angle_list[i]         = curr->angles[curr->trial_indices[i]%curr->num_angles];
        std::cout << "trial " << i << " angle: " << curr->angle_list[i] << ", robot:" << curr->trials[i].robot_id << std::endl;
    }

    
}


// // TODO: consider loading with binary using flatbuffer, rather than json
// void load_touch_training_one_robot(std::string file_name, Curriculum* curr)
// {
//     std::ifstream f(file_name);
//     json curriculum_json = json::parse(f);
//     curr->num_near_trials = curriculum_json["near_trials"].size();
//     curr->num_mid_trials = curriculum_json["mid_trials"].size();
//     curr->num_far_trials = curriculum_json["far_trials"].size();

//     // allocate memory to hold trials 
//     curr->name = (char*) malloc(100 * sizeof(char));
//     strncpy(curr->name, file_name.c_str(), 100);
//     curr->near_trials = (Trial*)malloc(sizeof(Trial) * curr->num_near_trials);
//     curr->mid_trials = (Trial*)malloc(sizeof(Trial) * curr->num_mid_trials);
//     curr->far_trials = (Trial*)malloc(sizeof(Trial) * curr->num_far_trials);

//     curr->pdist_near = std::uniform_int_distribution<int>(0, curr->num_near_trials - 1);
//     curr->pdist_mid = std::uniform_int_distribution<int>(0, curr->num_mid_trials - 1);  
//     curr->pdist_far = std::uniform_int_distribution<int>(0, curr->num_far_trials - 1);

//     for (int i = 0; i < curr->num_near_trials; i++) {
//         curr->near_trials[i].ball_xy.x = curriculum_json["near_trials"][i]["ball_xy"][0];
//         curr->near_trials[i].ball_xy.y = curriculum_json["near_trials"][i]["ball_xy"][1];
//         curr->near_trials[i].ball_xy.z = 0;
//     }

//     for (int i = 0; i < curr->num_mid_trials; i++) {
//         curr->mid_trials[i].ball_xy.x = curriculum_json["mid_trials"][i]["ball_xy"][0];
//         curr->mid_trials[i].ball_xy.y = curriculum_json["mid_trials"][i]["ball_xy"][1];
//         curr->mid_trials[i].ball_xy.z = 0;
//     }

//     for (int i = 0; i < curr->num_far_trials; i++) {
//         curr->far_trials[i].ball_xy.x = curriculum_json["far_trials"][i]["ball_xy"][0];
//         curr->far_trials[i].ball_xy.y = curriculum_json["far_trials"][i]["ball_xy"][1];
//         curr->far_trials[i].ball_xy.z = 0;
//     }
// }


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

// void trial_update_mj_ramps(Ramp* ramps, Trial* trial, mj_context* mj_c) 
// {
//     for (int i=0; i < 3; i++) {
//         if (i == trial->robot_id) {
//             vec3 mujoco_ramp_loc = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, trial->ramp_xyz);
//             mjtNum z_axis[3] = {0, 0, 1};
//             mjtNum new_wedge_pos[3] = {mujoco_ramp_loc.x / 1000, mujoco_ramp_loc.y / 1000, mujoco_ramp_loc.z / 1000};
//             mjtNum new_wedge_quat[4];
//             mju_axisAngle2Quat(new_wedge_quat, z_axis, trial->ramp_rz - 3.14159);
//             mjtNum pose_new_wedge[7] = {new_wedge_pos[0], new_wedge_pos[1], new_wedge_pos[2], new_wedge_quat[0], new_wedge_quat[1], new_wedge_quat[2], new_wedge_quat[3]};
//             mju_copy(&mj_c->d->qpos[ramps[i].mju_id], pose_new_wedge, 7);
//             ramps[i].state = OnArena;
//         } else {
//             mjtNum pose_new_wedge[7];
//             for (int j = 0; j < 7; j++) {
//                 pose_new_wedge[j] = ramps[i].initial_pose[j];
//             }
//             mju_copy(&mj_c->d->qpos[ramps[i].mju_id], pose_new_wedge, 7);
//             ramps[i].state = OnFloor;
//         }
//     }
// }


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

// opens JSON config file and sets up geometry of the robot rig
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
            for (u32 j=0; j<3; j++) { // column first
                for (u32 k=0; k<3; k++) {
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


// mat3 get_ramp_rotation_matrix(f32 ramp_angle)
// {
//     vec3 z_axis = {0.0f, 0.0f, 1.0f};
//     return mat3_affine_rotate(z_axis, ramp_angle);
// }

// vec3 get_ramp_grab_pos_from_marker(vec3 ramp_xyz, f32 ramp_angle)
// {
//     mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
//     vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
//     vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
//     return ramp_grab_xyz;
// }

// vec3 get_ball_drop_pos(f32 fx, vec3 ramp_xyz, f32 ramp_angle)
// {
//     // fx the offset to the marker
//     f32 ramp_angle_in_radian = radians(26.57);
//     f32 fz = -tan(ramp_angle_in_radian) * (fx);
//     fz += 19.05 + 10; // 10 mm for a gap on the ramp, 19.05mm for the height of marker?
//     vec3 marker_to_drop = {fx, 0.0f, fz};
//     mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
//     vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
//     return ramp_drop_xyz;
// }

f32 world2robot_rz_transfer_2c349(f32 world_angle, RobotData* robot_data)
{
    if(strcmp(robot_data->name, "optimus")==0) {
        return -world_angle;
    } else if(strcmp(robot_data->name, "grimlock")==0) {
        return -world_angle - M_PI_2;
    } else if (strcmp(robot_data->name, "bumblebee")==0) {
        return M_PI_2 -world_angle;
    } else {
        throw std::invalid_argument("Robot world2robot_rz_transfer not supported");
    }
}

// void set_robot_ramp_tcp(vec3 ramp_pos, f32 ramp_rz, RobotData* robot_data, RobotTCP* robot_tcp)
// {   
//     vec3 ramp_grab_pos = get_ramp_grab_pos_from_marker(ramp_pos, ramp_rz);
//     robot_tcp->ramp_tcp = coordinate_transfer(robot_data->rotation_matrix, robot_data->tvec, ramp_grab_pos) / 1000.0f;
//     robot_tcp->ramp_rz = world2robot_rz_transfer_2c349(ramp_rz, robot_data);     
// }

// void set_ramp_ball_drop_tcp(f32 fx, vec3 ramp_pos, f32 ramp_rz, RobotData* robot_data, RobotTCP* robot_tcp)
// {
    
//     vec3 ball_drop_pos = get_ball_drop_pos(fx, ramp_pos, ramp_rz);
//     robot_tcp->ball_tcp = coordinate_transfer(robot_data->rotation_matrix, robot_data->tvec, ball_drop_pos) / 1000.0f;
// }

#endif
