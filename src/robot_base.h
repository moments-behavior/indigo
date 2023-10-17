#ifndef ROBOTBASE
#define ROBOTBASE
#include "robot_control.h"
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;

struct RobotData 
{
    char* name;
    char* ip;
    char* offline_ip;
    mat3 rotation_matrix;
    vec3 tvec;
    ControlState robot_state;
    std::thread robot_thread;
    bool sync_virtual_robot = false;
    TSQueue<int> robot_queue;
};

struct Ramp 
{
    int index;   
};

struct RobotRig
{
    u32 num_robots;
    RobotData* robots;
};

void initialize_robot(RobotData* robot, const char* name , const char* ip, const char* offline_ip) 
{
    robot->name = (char*) malloc(32 * sizeof(char));
    strcpy(robot->name, name);

    robot->ip = (char*) malloc(64 * sizeof(char));
    strcpy(robot->ip, ip);

    robot->offline_ip = (char*) malloc(64 * sizeof(char));
    strcpy(robot->offline_ip, offline_ip);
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
    
    std::vector<std::string> robots_ordered = {"bumblebee", "optimus", "grimlock"};

    for (int i=0; i < robot_rig->num_robots; i++)
    {    
        auto it = std::find(robot_names.begin(), robot_names.end(), robots_ordered[i] + ".json");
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
}


#endif
