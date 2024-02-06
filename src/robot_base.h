#ifndef ROBOTBASE
#define ROBOTBASE
#include "robot_control.h"
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;
#include <pthread.h>
#include <enet/enet.h>

// robot basis
struct RobotTCP
{
    vec3 pos;
    f32 rz;
};

enum ObjectState
{
    OFFARENA = 0,
    ONARENA = 1,
    ONRAMP = 2
};

enum ObjectType
{
    SPHERE_T = 0,
    CUBE_T = 1,
    RAMP_T = 2
};

struct RigidObject
{
    ObjectState state;
    ObjectType type;
    f32 orien = 0.0f;           // radian
    vec3 pos = {0.0, 0.0, 0.0}; // mm
    bool mocap = false;
    int robot_id;
    int mju_id;
    float initial_pose[7];       // initial mujoco pose
    double initial_robot_tcp[6]; // actionalble initial tcp
    RobotTCP robot_tcp;          // future tcp in robot reference system
    double current_robot_tcp[6]; // actionable tcp
};

struct ThreadMessage
{
    int action;
    RigidObject *object;
};

struct ShelterContext
{
    bool offline = false;
    bool network_on = false;
    bool entry_open = true;
    ENetPeer *peer;
};

struct RobotData
{
    char *name;
    char *ip;
    char *offline_ip;
    mat3 rotation_matrix;
    vec3 tvec;
    ControlState control_state;
    bool sync_virtual_robot;
    TSQueue<ThreadMessage> *queue;
    std::thread *thread;
};

struct RobotRig
{
    u32 num_robots;
    RobotData *robots;
    RigidObject *ramps;
    RigidObject *obstacles;
    RigidObject *balls;
    u32 total_num_objects;
};

enum ActionType
{
    Inaction = 0,
    Remove = 1,
    Add = 2,
    Replace = 3
};

struct RobotAction
{
    ActionType action_type;
    ObjectType object_type;
    int object_idx;
    vec3 object_xyz;
    f32 object_rz;
};


struct ObjectVariables
{
    ObjectState state;
    vec3 xyz = {0.0, 0.0, 0.0}; // mm
    f32 rz = 0.0f; // radian
};


struct TrialOjectStates
{
    ObjectVariables ramps[3];
    ObjectVariables obstacles[3];
    ObjectVariables balls[3]; 
};

struct Trial
{
    RobotAction robot_actions[3];
    int robot_id; // for dropping the ball
    f32 drop_height; 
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
    std::thread *thread;
};

struct Curriculum
{
    char *name;
    Trial *trials;
    TrialOjectStates *t_objs;
    int num_trials;
};

vec3 coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord)
{
    return (rotation_matrix * coord + tv);
}

void initialize_robot(RobotData *robot, const char *name, const char *ip, const char *offline_ip)
{
    robot->name = (char *)malloc(32 * sizeof(char));
    strncpy(robot->name, name, 32);

    robot->ip = (char *)malloc(64 * sizeof(char));
    strncpy(robot->ip, ip, 64);

    robot->offline_ip = (char *)malloc(64 * sizeof(char));
    strncpy(robot->offline_ip, offline_ip, 64);

    robot->control_state.activate = false;
    robot->control_state.offline_mode = false;
    robot->control_state.stop = false;
    robot->control_state.jogging = false;
    robot->sync_virtual_robot = true;
}

void initialize_robot_rig_2c349(RobotRig *robot_rig)
{
    robot_rig->num_robots = 3;
    robot_rig->robots = (RobotData *)malloc(sizeof(RobotData) * robot_rig->num_robots);
    initialize_robot(&robot_rig->robots[0], "bumblebee", "192.168.20.30", "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "optimus", "192.168.20.31", "192.168.56.102");
    initialize_robot(&robot_rig->robots[2], "grimlock", "192.168.20.32", "192.168.56.103");
}

void initialize_mujoco_object(RigidObject *rigid_object, mj_context *mj_c, int robot_id, int object_type_offset, ObjectType object_type)
{
    rigid_object->state = OnFloor;
    rigid_object->mocap = false;
    rigid_object->mju_id = robot_id * 7 + object_type_offset;
    rigid_object->robot_id = robot_id;
    rigid_object->type = object_type;
    for (int i = 0; i < 7; i++)
    {
        rigid_object->initial_pose[i] = mj_c->d->qpos[rigid_object->mju_id + i];
    }
}

int get_object_mj_offset(mj_context *mj_c, std::string start_object_name)
{
    return mj_name2id(mj_c->m, mjOBJ_JOINT, start_object_name.c_str());
}

// void load_exp_three_robots(std::string file_name, Curriculum *curr)
// {
//     std::ifstream f(file_name);
//     json curriculum_json = json::parse(f);
//     curr->num_trials = curriculum_json.size();
//     curr->name = (char *)malloc(100 * sizeof(char));
//     strncpy(curr->name, file_name.c_str(), 100);
//     curr->trials = (Trial *)malloc(sizeof(Trial) * curr->num_trials);

//     for (int i = 0; i < curr->num_trials; i++)
//     {
//         std::string idx_str = std::to_string(i);
//         curr->trials[i].robot_id = curriculum_json[idx_str]["robot_id"];
//         if (curriculum_json[idx_str]["object_type"] == "ramp")
//         {
//             curr->trials[i].object_type = RAMP_T;
//         }
//         else if (curriculum_json[idx_str]["object_type"] == "obstacle")
//         {
//             curr->trials[i].object_type = CUBE_T;
//         }
//         else if (curriculum_json[idx_str]["object_type"] == "ball")
//         {
//             curr->trials[i].object_type = SPHERE_T;
//         }
//         else
//         {
//             std::cout << "Object type not supported." << std::endl;
//         }
//         curr->trials[i].object_idx = curriculum_json[idx_str]["object_idx"];
//         curr->trials[i].object_xyz.x = curriculum_json[idx_str]["xyz"][0];
//         curr->trials[i].object_xyz.y = curriculum_json[idx_str]["xyz"][1];
//         curr->trials[i].object_xyz.z = curriculum_json[idx_str]["xyz"][2];
//         curr->trials[i].object_rz = radians(curriculum_json[idx_str]["rz"]);
//         curr->trials[i].drop_height = curriculum_json[idx_str]["drop_height"];
//     }
// }

void mj_objects_to_initial_pose(RigidObject *object, mj_context *mj_c)
{
    for (int i = 0; i < 7; i++)
    {
        mj_c->d->qpos[object->mju_id + i] = object->initial_pose[i];
    }
}

void mj_object_type_update(RigidObject *objects, RobotAction *robot_action, mj_context *mj_c)
{
    if (robot_action->action_type == Remove) {
        mjtNum pose_new_wedge[7];
        for (int j = 0; j < 7; j++)
        {
            pose_new_wedge[j] = objects[robot_action->object_idx].initial_pose[j];
        }
        mju_copy(&mj_c->d->qpos[objects[robot_action->object_idx].mju_id], pose_new_wedge, 7);
        objects[robot_action->object_idx].state = OnFloor;
    } else {
        vec3 mujoco_object_loc = coordinate_transfer(rig2mujoco_r, rig2mujoco_tv, robot_action->object_xyz);
        mjtNum z_axis[3] = {0, 0, 1};
        mjtNum new_wedge_pos[3] = {mujoco_object_loc.x / 1000, mujoco_object_loc.y / 1000, mujoco_object_loc.z / 1000};
        mjtNum new_wedge_quat[4];
        mju_axisAngle2Quat(new_wedge_quat, z_axis, robot_action->object_rz - 3.14159);
        mjtNum pose_new_wedge[7] = {new_wedge_pos[0], new_wedge_pos[1], new_wedge_pos[2], new_wedge_quat[0], new_wedge_quat[1], new_wedge_quat[2], new_wedge_quat[3]};
        mju_copy(&mj_c->d->qpos[objects[robot_action->object_idx].mju_id], pose_new_wedge, 7);
        objects[robot_action->object_idx].state = OnArena;
    }
}

void trial_update_mj_objects(RobotRig *robot_rig, Trial *trial, mj_context *mj_c)
{

    for (int i = 0; i < 3; i++) {
        if (trial->robot_actions[i].action_type != Inaction) {
            switch (trial->robot_actions[i].object_type) {
                case RAMP_T:
                    mj_object_type_update(robot_rig->ramps, &trial->robot_actions[i], mj_c);
                    break;
                case CUBE_T:
                    mj_object_type_update(robot_rig->obstacles, &trial->robot_actions[i], mj_c);
                    break;
            }
        }
    }
}

std::vector<std::string> string_split(std::string s, std::string delimiter)
{
    size_t pos_start = 0, pos_end, delim_len = delimiter.length();
    std::string token;
    std::vector<std::string> res;

    while ((pos_end = s.find(delimiter, pos_start)) != std::string::npos)
    {
        token = s.substr(pos_start, pos_end - pos_start);
        pos_start = pos_end + delim_len;
        res.push_back(token);
    }

    res.push_back(s.substr(pos_start));
    return res;
}

void load_robot_configs(RobotRig *robot_rig, const char *folder_name)
{
    std::vector<std::string> robot_config_files;
    std::vector<std::string> robot_names;

    for (const auto &entry : std::filesystem::directory_iterator(folder_name))
    {
        robot_config_files.push_back(entry.path().string());
    }

    for (auto &robot : robot_config_files)
    {
        // get the serial number
        std::string delimiter = "/";
        std::vector<std::string> tokenized_path = string_split(robot, delimiter);
        robot_names.push_back(tokenized_path.back());
    }

    for (int i = 0; i < robot_rig->num_robots; i++)
    {
        std::string which_robot = robot_rig->robots[i].name;
        auto it = std::find(robot_names.begin(), robot_names.end(), which_robot + ".json");
        if (it != robot_names.end())
        {
            auto config_idx = std::distance(robot_names.begin(), it);
            std::cout << "Load robot json file: " << robot_config_files[config_idx] << std::endl;

            std::ifstream f(robot_config_files[config_idx]);
            json robot_json = json::parse(f);
            for (u32 j = 0; j < 3; j++)
            { // column first
                for (u32 k = 0; k < 3; k++)
                {
                    robot_rig->robots[i].rotation_matrix.elements[j][k] = robot_json["rotation_matrix"][j][k];
                }
            }

            robot_rig->robots[i].tvec.x = robot_json["tvec"][0];
            robot_rig->robots[i].tvec.y = robot_json["tvec"][1];
            robot_rig->robots[i].tvec.z = robot_json["tvec"][2];
        }
    }
}

mat3 get_object_rotation_matrix(f32 ramp_angle)
{
    vec3 z_axis = {0.0f, 0.0f, 1.0f};
    return mat3_affine_rotate(z_axis, ramp_angle);
}

vec3 get_ramp_grab_pos_from_marker(vec3 object_xyz, f32 ramp_angle)
{
    mat3 ramp_rotation_matrix = get_object_rotation_matrix(ramp_angle);
    vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
    vec3 ramp_grab_xyz = object_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

vec3 get_ball_drop_pos(f32 fz, f32 fx, vec3 ramp_xyz, f32 ramp_orien)
{
    // (fx, 0, fz) is the offset relative to marker
    vec3 marker_to_drop = {fx, 0.0f, fz};
    print_vec(marker_to_drop);
    printf("\n");

    mat3 ramp_rotation_matrix = get_object_rotation_matrix(ramp_orien);
    vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;

    print_vec(ramp_drop_xyz);
    printf("\n");
    return ramp_drop_xyz;
}

vec3 inverse_coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord)
{
    // get inverse transfer
    mat3 inverse_r_matrix = transpose(rotation_matrix);
    vec3 inverse_tv = inverse_r_matrix * tv * (-1.0f);
    return (inverse_r_matrix * coord + inverse_tv);
}

f32 world2robot_rz_transfer_2c349(f32 world_angle, RobotData *robot_data)
{
    if (strcmp(robot_data->name, "optimus") == 0)
    {
        return -world_angle;
    }
    else if (strcmp(robot_data->name, "grimlock") == 0)
    {
        return -world_angle - M_PI_2;
    }
    else if (strcmp(robot_data->name, "bumblebee") == 0)
    {
        return M_PI_2 - world_angle;
    }
    else
    {
        throw std::invalid_argument("Robot world2robot_rz_transfer not supported");
    }
}

void set_robot_ramp_tcp(vec3 ramp_pos, f32 ramp_rz, RobotData *robot_data, RobotTCP *robot_tcp)
{
    vec3 ramp_grab_pos = get_ramp_grab_pos_from_marker(ramp_pos, ramp_rz);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix, robot_data->tvec, ramp_grab_pos) / 1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(ramp_rz, robot_data);
}

void set_robot_obstacle_tcp(vec3 pos, f32 rz, RobotData *robot_data, RobotTCP *robot_tcp)
{
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix, robot_data->tvec, pos) / 1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(rz, robot_data);
}

f32 get_fx_to_marker(f32 fz, f32 offset, f32 marker_height)
{
    f32 ramp_angle_in_radian = radians(26.57);
    return -(fz - offset - marker_height) / tan(ramp_angle_in_radian);
}

void set_ramp_ball_drop_tcp(f32 fz, vec3 ramp_pos, f32 ramp_rz, RobotData *robot_data, RobotTCP *robot_tcp, f32 ramp_rz_robot)
{
    f32 height_offset = 19.5 + 12;
    f32 ramp_marker_height = 75.05;
    f32 fx_to_marker = get_fx_to_marker(fz, height_offset, ramp_marker_height);
    f32 fz_to_marker = fz - ramp_marker_height;

    vec3 ball_drop_pos = get_ball_drop_pos(fz_to_marker, fx_to_marker, ramp_pos, ramp_rz);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix, robot_data->tvec, ball_drop_pos) / 1000.0f;
    robot_tcp->rz = ramp_rz_robot;
}

#endif
