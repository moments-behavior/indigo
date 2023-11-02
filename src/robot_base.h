#ifndef ROBOTBASE
#define ROBOTBASE
#include "robot_control.h"
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;
#include <pthread.h> 

struct RobotData 
{
    char* name;
    char* ip;
    char* offline_ip;
    mat3 rotation_matrix;
    vec3 tvec;
    ControlState robot_state;
    bool sync_virtual_robot;
    TSQueue<int>* queue;
    std::thread* thread; 
};


struct Ramp 
{
    u32 state;
    f32 orien = 0.0f; // radian  
    vec3 pos = {0.0, 0.0, 0.0}; // mm
    bool mocap=false;
};


struct Ball
{
    u32 index = 0; 
    vec3 world_pos = {0.0, 0.0, 0.0};
};

struct RobotRig
{
    u32 num_robots;
    RobotData* robots;
};

void initialize_robot(RobotData* robot, const char* name , const char* ip, const char* offline_ip) 
{
    robot->name = (char*) malloc(32 * sizeof(char));
    strncpy(robot->name, name, 32);

    robot->ip = (char*) malloc(64 * sizeof(char));
    strncpy(robot->ip, ip, 64);

    robot->offline_ip = (char*) malloc(64 * sizeof(char));
    strncpy(robot->offline_ip, offline_ip, 64);

    robot->robot_state.activate = false;
    robot->robot_state.offline_mode = false;
    robot->robot_state.stop = false;
    robot->robot_state.jogging = false;
    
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
        
            std::ifstream f(robot_config_files[config_idx]);
            json robot_json = json::parse(f);
            for (u32 j=0; j<3; j++) { // column first
                for (u32 k=0; k<3; k++) {
                    robot_rig->robots[i].rotation_matrix.elements[j][k] = robot_json["rotation_matrix"][j][k];
                }
            }
            
            robot_rig->robots[i].tvec.x = robot_json["tvec"][0];
            robot_rig->robots[i].tvec.y = robot_json["tvec"][1];
            robot_rig->robots[i].tvec.z = robot_json["tvec"][2];
        }
    }
}



void load_exp_rig_mm_degree(std::string file_name, std::vector<vec3>& curriculum_ramp_loc, std::vector<f32>& curriculum_ramp_rz)
{
    std::ifstream f(file_name);
    json curriculum_json = json::parse(f);
    
    for (int i = 0; i < curriculum_json["ramp_xyz"].size(); i++) {
        vec3 ramp_loc = {curriculum_json["ramp_xyz"][i][0], curriculum_json["ramp_xyz"][i][1], curriculum_json["ramp_xyz"][i][2]};
        curriculum_ramp_loc.push_back(ramp_loc);
    }

    std::vector<f32> curriculum_ramp_rz_degree;
    for (int i = 0; i < curriculum_json["ramp_rz"].size(); i++) {
        curriculum_ramp_rz_degree.push_back(curriculum_json["ramp_rz"][i]);
    }

    for (int i = 0; i < curriculum_json["ramp_rz"].size(); i++) {
        curriculum_ramp_rz.push_back(radians(curriculum_ramp_rz_degree.at(i)));
    }

    for (int i = 0; i < curriculum_ramp_loc.size(); i++) {
        printf("ramp at (mm): ");
        print_vec(curriculum_ramp_loc[i]);
        printf(", orientation: (radian): %f \n", curriculum_ramp_rz[i]);
    }
}


vec3 world_to_robot_tcp_transform(mat3 robot_rotation_matrix, vec3 robot_tv, vec3 world_coord)
{
    return (robot_rotation_matrix * world_coord + robot_tv) / 1000.0f;
}

mat3 get_ramp_rotation_matrix(f32 ramp_angle)
{
    vec3 z_axis = {0.0f, 0.0f, 1.0f};
    return mat3_affine_rotate(z_axis, ramp_angle);
}


vec3 get_ramp_grab_xyz_from_marker(vec3 ramp_xyz, f32 ramp_angle)
{
    mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
    vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
    vec3 ramp_grab_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

vec3 get_ball_drop_xyz(f32 fx, vec3 ramp_xyz, f32 ramp_angle)
{
    // fx the offset to the marker
    f32 ramp_angle_in_radian = radians(26.57);
    f32 fz = -tan(ramp_angle_in_radian) * (fx);
    fz += 19.05 + 10; // 10 mm for a gap on the ramp, 19.05mm for the height of marker?
    vec3 marker_to_drop = {fx, 0.0f, fz};
    mat3 ramp_rotation_matrix = get_ramp_rotation_matrix(ramp_angle);
    vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;
    return ramp_drop_xyz;
}

vec3 coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord)
{
    return (rotation_matrix * coord + tv);
}

#endif
