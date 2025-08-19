#ifndef ROBOTBASE
#define ROBOTBASE
#include "fetch_curr_generated.h"
#include "json.hpp"
#include "math.h"
#include "robot_control.h"
#include <atomic>
#include <enet/enet.h>
#include <fstream>
#include <pthread.h>
#include <string>
using json = nlohmann::json;

// robot basis
struct RobotTCP {
    vec3 pos;
    f32 rz;
};

enum ObjectState {
    OFFARENA = 0,
    ONARENA = 1,
    ONRAMP = 2,
    ONRAMPFAKE = 3 // for distractor ramp ball
};

struct ObjectVariables {
    ObjectState state;
    vec3 xyz = {0.0, 0.0, 0.0}; // mm
    f32 rz = 0.0f;              // radian
};

struct RigidObject {
    ObjectVariables t_state;
    bool mocap = false;
    int mju_id;
    int mju_id_qv;
    float initial_pose[7];       // initial mujoco pose
    double initial_robot_tcp[6]; // actionalble initial tcp
    RobotTCP robot_tcp;          // future tcp in robot reference system
    double current_robot_tcp[6]; // actionable tcp
};

struct ThreadMessage {
    int action;
    RigidObject *object;
};

struct ShelterContext {
    bool offline = false;
    bool network_on = false;
    std::atomic_bool entry_open = true;
    ENetPeer *peer;
};

struct RobotData {
    std::string name;
    std::string ip;
    std::string offline_ip;
    mat3 rotation_matrix;
    vec3 tvec;
    ControlState control_state;
    bool sync_virtual_robot;
    TSQueue<ThreadMessage> *queue;
    std::thread *thread;
    RTDEReceiveInterface *robot_receive;
    DashboardClient *dash;
};

struct RobotRig {
    u32 num_robots;
    RobotData robots[3];
    RigidObject ramps[3];
    RigidObject obstacles[3];
    RigidObject balls[3];
    RigidObject give_balls[3];
    int decrese_ball_counter[3];
    bool dispenser_close[3];
    int max_number_of_dispense_balls = 25;
};

enum ActionType { Inaction = 0, Remove = 1, Add = 2, Replace = 3 };

struct Trial {
    std::string name;
    ObjectVariables ramps[3];
    ObjectVariables obstacles[3];
    ObjectVariables balls[3];
    ObjectVariables give_balls[3];
};

enum TrialState {
    TR_IDLE,
    TR_SELECT_TRIAL,
    TR_START_NEW,
    TR_WAIT_SETUP,
    TR_WAIT_OPEN_DOOR,
    TR_OPEN_DOOR,
    TR_WAIT_BALL_TRIGGER,
    TR_BALL_DROP,
    TR_BALL_DROP_VISION,
    TR_SIMULATE_BALL,
    TR_WAIT_RAT_FETCH,
    TR_GIVE_BALL,
    TR_EXIT,
    TR_OPEN_GRIPPER,
    TR_WAIT_Robot_Move_Away
};

static const char *const TrialStateNames[] = {
    [TR_IDLE] = "TR_IDLE",
    [TR_SELECT_TRIAL] = "TR_SELECT_TRIAL",
    [TR_START_NEW] = "TR_START_NEW",
    [TR_WAIT_SETUP] = "TR_WAIT_SETUP",
    [TR_WAIT_OPEN_DOOR] = "TR_WAIT_OPEN_DOOR",
    [TR_OPEN_DOOR] = "TR_OPEN_DOOR",
    [TR_WAIT_BALL_TRIGGER] = "TR_WAIT_BALL_TRIGGER",
    [TR_BALL_DROP] = "TR_BALL_DROP",
    [TR_BALL_DROP_VISION] = "TR_BALL_DROP_VISION",
    [TR_SIMULATE_BALL] = "TR_SIMULATE_BALL",
    [TR_WAIT_RAT_FETCH] = "TR_WAIT_RAT_FETCH",
    [TR_GIVE_BALL] = "TR_GIVE_BALL",
    [TR_EXIT] = "TR_EXIT"};

enum SessionState { SessionIdle, CurriculumLoaded, SessionRunning };

enum CurrMode { SingleBallTrain, RampBallTrain, Automatic, VisionTest };

struct Curriculum {
    bool play_sound = true;
    bool auto_door_open = true;
    SessionState session_state = SessionIdle;
    CurrMode curr_mode = Automatic;
    TrialState state = TR_IDLE;
    int start_from = 0;
    int which_trial = -1;
    int trial_counter = 0;
    int success = 0;
    int fail = 0;
    float acc_reward = 0;
    std::thread *thread;
    std::vector<Trial> exp_curr;
    std::string name;
};

void prepare_application_folders(std::string indigo_root_dir_str) {
    std::filesystem::path indigo_root_dir(indigo_root_dir_str);

    std::string curr_path_str = indigo_root_dir_str + "/curriculum";
    std::filesystem::path curr_path(curr_path_str);

    std::string log_path_str = indigo_root_dir_str + "/logs";
    std::filesystem::path log_path(log_path_str);

    std::string robot_data_path_str = indigo_root_dir_str + "/programs";
    std::filesystem::path robot_data_path(robot_data_path_str);

    if (!std::filesystem::exists(indigo_root_dir)) {
        if (std::filesystem::create_directory(indigo_root_dir)) {
            if (!std::filesystem::exists(curr_path)) {
                std::filesystem::create_directories(curr_path);
            }
            if (!std::filesystem::exists(robot_data_path)) {
                std::filesystem::create_directories(robot_data_path);
            }
        }
    }
}

void initialize_fields_in_curriculum(Curriculum *curr) {
    int num_trials = curr->exp_curr.size();
    curr->session_state = SessionIdle;
    curr->state = TR_IDLE;
    curr->start_from = 0;
    curr->which_trial = -1;
    curr->success = 0;
    curr->acc_reward = 0;
}

vec3 coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord) {
    return (rotation_matrix * coord + tv);
}

void initialize_robot(RobotData *robot, std::string name, std::string ip,
                      std::string offline_ip) {
    robot->name = name;
    robot->ip = ip;
    robot->offline_ip = offline_ip;

    robot->control_state.activate = false;
    robot->control_state.offline_mode = false;
    robot->control_state.stop = false;
    robot->control_state.mode = RemoteMode;
    robot->sync_virtual_robot = true;
}

void initialize_robot_rig_2c349(RobotRig *robot_rig) {
    robot_rig->num_robots = 3;
    initialize_robot(&robot_rig->robots[0], "bumblebee", "192.168.20.30",
                     "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "optimus", "192.168.20.31",
                     "192.168.56.102");
    initialize_robot(&robot_rig->robots[2], "grimlock", "192.168.20.32",
                     "192.168.56.103");
    for (int i = 0; i < robot_rig->num_robots; i++) {
        robot_rig->decrese_ball_counter[i] =
            robot_rig->max_number_of_dispense_balls;
        robot_rig->dispenser_close[i] = true;
    }
}

void initialize_mujoco_object(RigidObject *rigid_object, mj_context *mj_c,
                              int robot_id, int object_type_offset) {
    rigid_object->t_state.state = OFFARENA;
    rigid_object->mocap = false;
    rigid_object->mju_id = robot_id * 7 + object_type_offset;
    for (int i = 0; i < 7; i++) {
        rigid_object->initial_pose[i] = mj_c->d->qpos[rigid_object->mju_id + i];
    }
}

void initialize_mujoco_ball_qv(RigidObject *rigid_object, mj_context *mj_c,
                               int robot_id, int object_type_offset) {
    rigid_object->mju_id_qv = robot_id * 6 + object_type_offset;
}

int get_object_mj_offset(mj_context *mj_c, std::string start_object_name) {
    return mj_name2id(mj_c->m, mjOBJ_JOINT, start_object_name.c_str());
}

void load_curriculum(Curriculum *curr, std::string curr_file_name,
                     bool merge_load) {
    if (!merge_load) {
        curr->exp_curr.clear();
    }

    std::ifstream infile;
    infile.open(curr_file_name, std::ios::binary | std::ios::in);
    infile.seekg(0, std::ios::end);
    int length = infile.tellg();
    infile.seekg(0, std::ios::beg);
    char *data = new char[length];
    infile.read(data, length);
    infile.close();
    std::cout << "load curriculum: " << curr_file_name << std::endl;

    std::string delimiter = "/";
    std::vector<std::string> tokenized_path =
        string_split(curr_file_name, delimiter);

    std::string last_element = tokenized_path.back();
    int pos = last_element.find(".");
    std::string curr_name = last_element.substr(0, pos);

    auto curr_flat = FetchCurr::GetCurr(data);
    auto trials = curr_flat->trials();
    int num_trials = trials->size();

    for (int i = 0; i < num_trials; i++) {
        Trial one_trial;
        auto trial_flat = trials->Get(i);

        if (merge_load) {
            one_trial.name = curr_name + "_" + trial_flat->name()->str();
        } else {
            one_trial.name = trial_flat->name()->str();
        }

        auto ramps_flat = trial_flat->ramps();
        for (int j = 0; j < 3; j++) {
            auto ramp_flat = ramps_flat->Get(j);
            if (ramp_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                one_trial.ramps[j].state = OFFARENA;
            } else {
                one_trial.ramps[j].state = ONARENA;
                one_trial.ramps[j].xyz.x = ramp_flat->xyz()->x();
                one_trial.ramps[j].xyz.y = ramp_flat->xyz()->y();
                one_trial.ramps[j].xyz.z = ramp_flat->xyz()->z();
                one_trial.ramps[j].rz = ramp_flat->rz();
            }
        }

        auto obstacles_flat = trial_flat->obstacles();
        for (int j = 0; j < 3; j++) {
            auto obstacle_flat = obstacles_flat->Get(j);
            if (obstacle_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                one_trial.obstacles[j].state = OFFARENA;
            } else {
                one_trial.obstacles[j].state = ONARENA;
                one_trial.obstacles[j].xyz.x = obstacle_flat->xyz()->x();
                one_trial.obstacles[j].xyz.y = obstacle_flat->xyz()->y();
                one_trial.obstacles[j].xyz.z = obstacle_flat->xyz()->z();
                one_trial.obstacles[j].rz = obstacle_flat->rz();
            }
        }

        auto balls_flat = trial_flat->balls();
        for (int j = 0; j < 3; j++) {
            auto ball_flat = balls_flat->Get(j);
            if (ball_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                one_trial.balls[j].state = OFFARENA;
            } else if (ball_flat->state() == FetchCurr::ObjectState_ONRAMP) {
                one_trial.balls[j].state = ONRAMP;
                one_trial.balls[j].xyz.x = ball_flat->xyz()->x();
                one_trial.balls[j].xyz.y = ball_flat->xyz()->y();
                one_trial.balls[j].xyz.z = ball_flat->xyz()->z();
                one_trial.balls[j].rz = ball_flat->rz();
            } else {
                one_trial.balls[j].state = ONARENA;
                one_trial.balls[j].xyz.x = ball_flat->xyz()->x();
                one_trial.balls[j].xyz.y = ball_flat->xyz()->y();
                one_trial.balls[j].xyz.z = ball_flat->xyz()->z();
                one_trial.balls[j].rz = ball_flat->rz();
            }
        }

        auto give_balls_flat = trial_flat->give_balls();
        if (give_balls_flat != 0) {
            for (int j = 0; j < 3; j++) {
                auto give_ball_flat = give_balls_flat->Get(j);
                if (give_ball_flat->state() ==
                    FetchCurr::ObjectState_OFFARENA) {
                    one_trial.give_balls[j].state = OFFARENA;
                } else {
                    one_trial.give_balls[j].state = ONARENA;
                    one_trial.give_balls[j].xyz.x = give_ball_flat->xyz()->x();
                    one_trial.give_balls[j].xyz.y = give_ball_flat->xyz()->y();
                    one_trial.give_balls[j].xyz.z = give_ball_flat->xyz()->z();
                    one_trial.give_balls[j].rz = give_ball_flat->rz();
                }
            }
        }
        curr->exp_curr.push_back(one_trial);
    }

    if (!merge_load) {
        curr->name = curr_name;
    }

    initialize_fields_in_curriculum(curr);
}

void save_curriculum(Curriculum *curr, flatbuffers::FlatBufferBuilder *builder,
                     std::string curr_name) {
    builder->Clear();

    std::vector<flatbuffers::Offset<FetchCurr::Trial>> trials_vector;

    for (int i = 0; i < curr->exp_curr.size(); i++) {
        Trial *trial = &curr->exp_curr[i];
        auto trial_name = builder->CreateString(trial->name);

        std::vector<flatbuffers::Offset<FetchCurr::ObjectVariables>>
            ramps_vector;
        for (int j = 0; j < 3; j++) {
            flatbuffers::Offset<FetchCurr::ObjectVariables> one_ramp;
            if (trial->ramps[j].state == ONARENA) {
                auto xyz = FetchCurr::Vec3(trial->ramps[j].xyz.x,
                                           trial->ramps[j].xyz.y,
                                           trial->ramps[j].xyz.z);
                one_ramp = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_ONARENA, &xyz,
                    trial->ramps[j].rz);
            } else {
                one_ramp = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_OFFARENA);
            }
            ramps_vector.push_back(one_ramp);
        }
        auto ramps = builder->CreateVector(ramps_vector);

        std::vector<flatbuffers::Offset<FetchCurr::ObjectVariables>>
            obstacles_vector;
        for (int j = 0; j < 3; j++) {
            flatbuffers::Offset<FetchCurr::ObjectVariables> one_obstacle;
            if (trial->obstacles[j].state == ONARENA) {
                auto xyz = FetchCurr::Vec3(trial->obstacles[j].xyz.x,
                                           trial->obstacles[j].xyz.y,
                                           trial->obstacles[j].xyz.z);
                one_obstacle = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_ONARENA, &xyz,
                    trial->obstacles[j].rz);
            } else {
                one_obstacle = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_OFFARENA);
            }
            obstacles_vector.push_back(one_obstacle);
        }
        auto obstacles = builder->CreateVector(obstacles_vector);

        std::vector<flatbuffers::Offset<FetchCurr::ObjectVariables>>
            balls_vector;
        for (int j = 0; j < 3; j++) {
            flatbuffers::Offset<FetchCurr::ObjectVariables> one_ball;
            if (trial->balls[j].state == ONARENA) {
                auto xyz = FetchCurr::Vec3(trial->balls[j].xyz.x,
                                           trial->balls[j].xyz.y,
                                           trial->balls[j].xyz.z);
                one_ball = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_ONARENA, &xyz,
                    trial->balls[j].rz);
            } else if (trial->balls[j].state == ONRAMP) {
                auto xyz = FetchCurr::Vec3(trial->balls[j].xyz.x,
                                           trial->balls[j].xyz.y,
                                           trial->balls[j].xyz.z);
                one_ball = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_ONRAMP, &xyz,
                    trial->balls[j].rz);
            } else {
                one_ball = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_OFFARENA);
            }
            balls_vector.push_back(one_ball);
        }
        auto balls = builder->CreateVector(balls_vector);

        std::vector<flatbuffers::Offset<FetchCurr::ObjectVariables>>
            give_balls_vector;
        for (int j = 0; j < 3; j++) {
            flatbuffers::Offset<FetchCurr::ObjectVariables> one_give_ball;
            if (trial->give_balls[j].state == ONARENA) {
                auto xyz = FetchCurr::Vec3(trial->give_balls[j].xyz.x,
                                           trial->give_balls[j].xyz.y,
                                           trial->give_balls[j].xyz.z);
                one_give_ball = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_ONARENA, &xyz,
                    trial->give_balls[j].rz);
            } else {
                one_give_ball = FetchCurr::CreateObjectVariables(
                    *builder, FetchCurr::ObjectState_OFFARENA);
            }
            give_balls_vector.push_back(one_give_ball);
        }
        auto give_balls = builder->CreateVector(give_balls_vector);

        auto one_trial = FetchCurr::CreateTrial(*builder, trial_name, ramps,
                                                obstacles, balls, give_balls);
        trials_vector.push_back(one_trial);
    }
    auto trials = builder->CreateVector(trials_vector);
    auto curr_flat = FetchCurr::CreateCurr(*builder, trials);
    builder->Finish(curr_flat);

    uint8_t *buf = builder->GetBufferPointer();
    int size = builder->GetSize();

    std::ofstream ofile(curr_name, std::ios::binary);
    ofile.write((char *)buf, size);
    ofile.close();
    builder->Clear();
}

void load_robot_configs(RobotRig *robot_rig, const char *folder_name) {
    std::vector<std::string> robot_config_files;
    std::vector<std::string> robot_names;

    for (const auto &entry : std::filesystem::directory_iterator(folder_name)) {
        robot_config_files.push_back(entry.path().string());
    }

    for (auto &robot : robot_config_files) {
        // get the serial number
        std::string delimiter = "/";
        std::vector<std::string> tokenized_path =
            string_split(robot, delimiter);
        robot_names.push_back(tokenized_path.back());
    }

    for (int i = 0; i < robot_rig->num_robots; i++) {
        std::string which_robot = robot_rig->robots[i].name;
        auto it = std::find(robot_names.begin(), robot_names.end(),
                            which_robot + ".json");
        if (it != robot_names.end()) {
            auto config_idx = std::distance(robot_names.begin(), it);
            std::cout << "Load robot json file: "
                      << robot_config_files[config_idx] << std::endl;

            std::ifstream f(robot_config_files[config_idx]);
            json robot_json = json::parse(f);
            for (u32 j = 0; j < 3; j++) { // column first
                for (u32 k = 0; k < 3; k++) {
                    robot_rig->robots[i].rotation_matrix.elements[j][k] =
                        robot_json["rotation_matrix"][j][k];
                }
            }

            robot_rig->robots[i].tvec.x = robot_json["tvec"][0];
            robot_rig->robots[i].tvec.y = robot_json["tvec"][1];
            robot_rig->robots[i].tvec.z = robot_json["tvec"][2];
        }
    }
}

mat3 get_object_rotation_matrix(f32 ramp_angle) {
    vec3 z_axis = {0.0f, 0.0f, 1.0f};
    return mat3_affine_rotate(z_axis, ramp_angle);
}

vec3 get_ramp_grab_pos_from_marker(vec3 object_xyz, f32 ramp_angle) {
    mat3 ramp_rotation_matrix = get_object_rotation_matrix(ramp_angle);
    vec3 marker_to_grap = {-74.5f, 0.0f, 0.0f}; // height 13cm
    vec3 ramp_grab_xyz = object_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

vec3 get_ball_drop_pos(f32 fz, f32 fx, vec3 ramp_xyz, f32 ramp_orien) {
    // (fx, 0, fz) is the offset relative to marker
    vec3 marker_to_drop = {fx, 0.0f, fz};
    // print_vec(marker_to_drop);
    // printf("\n");

    mat3 ramp_rotation_matrix = get_object_rotation_matrix(ramp_orien);
    // vec3 temp = ramp_rotation_matrix * marker_to_drop;
    // print_vec(temp);
    // printf("\n");
    vec3 ramp_drop_xyz = ramp_xyz + ramp_rotation_matrix * marker_to_drop;

    // print_vec(ramp_drop_xyz);
    // printf("\n");
    return ramp_drop_xyz;
}

vec3 inverse_coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord) {
    // get inverse transfer
    mat3 inverse_r_matrix = transpose(rotation_matrix);
    vec3 inverse_tv = inverse_r_matrix * tv * (-1.0f);
    return (inverse_r_matrix * coord + inverse_tv);
}

f32 world2robot_rz_transfer_2c349(f32 world_angle, RobotData *robot_data) {
    if (robot_data->name == "optimus") {
        return -world_angle;
    } else if (robot_data->name == "grimlock") {
        return -world_angle - M_PI_2;
    } else if (robot_data->name == "bumblebee") {
        return M_PI_2 - world_angle;
    } else {
        throw std::invalid_argument(
            "Robot world2robot_rz_transfer not supported");
    }
}

vec3 get_container_grab_pos_from_center(vec3 object_xyz, f32 container_angle,
                                        int robot_id) {
    mat3 ramp_rotation_matrix = get_object_rotation_matrix(container_angle);
    // vec3 marker_to_grap = {-56.0f, 0.0f, 12.0f};
    vec3 marker_to_grap;
    if (robot_id != 2) {
        marker_to_grap = {0.0f, -56.0f, 12.0f};
    } else {
        marker_to_grap = {0.0f, 56.0f, 12.0f};
    }
    vec3 ramp_grab_xyz = object_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

void set_robot_container_tcp(vec3 container_pos, f32 container_rz,
                             RobotData *robot_data, RobotTCP *robot_tcp,
                             int robot_id) {
    vec3 container_grab_pos = get_container_grab_pos_from_center(
        container_pos, container_rz, robot_id);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, container_grab_pos) /
                     1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(container_rz, robot_data);
}

void set_next_container_tcp(RigidObject *container,
                            ObjectVariables *next_ramp_state_v,
                            RobotData *robot_data, int robot_id) {
    set_robot_container_tcp(next_ramp_state_v->xyz, next_ramp_state_v->rz,
                            robot_data, &container->robot_tcp, robot_id);
    container->t_state.xyz = next_ramp_state_v->xyz;
    container->t_state.rz = next_ramp_state_v->rz;
}

void set_robot_ramp_tcp(vec3 ramp_pos, f32 ramp_rz, RobotData *robot_data,
                        RobotTCP *robot_tcp) {
    vec3 ramp_grab_pos = get_ramp_grab_pos_from_marker(ramp_pos, ramp_rz);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, ramp_grab_pos) /
                     1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(ramp_rz, robot_data);
}

void set_robot_obstacle_tcp(vec3 pos, f32 rz, RobotData *robot_data,
                            RobotTCP *robot_tcp) {
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, pos) /
                     1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(rz, robot_data);
}

void set_robot_ball_tcp(vec3 pos, RobotData *robot_data, RobotTCP *robot_tcp) {
    // ignore orientation for now
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, pos) /
                     1000.0f;
}

f32 get_fx_to_marker(f32 fz, f32 marker_height) {
    f32 ramp_angle_in_radian = radians(26.57);
    return -(fz - marker_height) / tan(ramp_angle_in_radian);
}

vec3 get_ball_drop_ramp_world(f32 fz, vec3 ramp_pos, f32 ramp_rz) {
    f32 ramp_marker_height = ramp_pos.z;
    f32 fx_to_marker = get_fx_to_marker(fz, ramp_marker_height);
    f32 fz_to_marker = fz - ramp_marker_height;

    vec3 ball_drop_pos =
        get_ball_drop_pos(fz_to_marker, fx_to_marker, ramp_pos, ramp_rz);
    print_vec(ball_drop_pos);
    printf("\n");

    f32 height_offset = 19.5 + 12 + 28; // 3mm higher
    ball_drop_pos.z += height_offset;
    return ball_drop_pos;
}

void set_ramp_ball_drop_tcp(f32 fz, vec3 ramp_pos, f32 ramp_rz,
                            RobotData *robot_data, RobotTCP *robot_tcp,
                            f32 ramp_rz_robot) {
    vec3 ball_drop_pos = get_ball_drop_ramp_world(fz, ramp_pos, ramp_rz);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, ball_drop_pos) /
                     1000.0f;
    // std:: cout << "ball robot tcp: " << std::endl;
    // print_vec(robot_tcp->pos);
    printf("\n");
    robot_tcp->rz = ramp_rz_robot;
}

void set_next_ramp_tcp(RigidObject *ramp, ObjectVariables *next_ramp_state_v,
                       RobotData *robot_data) {
    set_robot_ramp_tcp(next_ramp_state_v->xyz, next_ramp_state_v->rz,
                       robot_data, &ramp->robot_tcp);
    ramp->t_state.xyz = next_ramp_state_v->xyz;
    ramp->t_state.rz = next_ramp_state_v->rz;
}

void set_next_ramp_ball_tcp(RigidObject *ramp, RigidObject *ball,
                            ObjectVariables *ball_state_v,
                            RobotData *robot_data) {
    set_ramp_ball_drop_tcp(ball_state_v->xyz.z, ramp->t_state.xyz,
                           ramp->t_state.rz, robot_data, &ball->robot_tcp,
                           ramp->robot_tcp.rz);
}

void set_next_obstacle_tcp(RigidObject *obstacle,
                           ObjectVariables *next_object_state_v,
                           RobotData *robot_data) {
    set_robot_obstacle_tcp(next_object_state_v->xyz, next_object_state_v->rz,
                           robot_data, &obstacle->robot_tcp);
    obstacle->t_state.xyz = next_object_state_v->xyz;
    obstacle->t_state.rz = next_object_state_v->rz;
}

void set_next_ball_tcp(RigidObject *ball, ObjectVariables *next_object_state_v,
                       RobotData *robot_data) {
    set_robot_ball_tcp(next_object_state_v->xyz, robot_data, &ball->robot_tcp);
    ball->t_state.xyz = next_object_state_v->xyz;
}

void mj_objects_to_initial_pose(RigidObject *object, mj_context *mj_c,
                                bool zero_qvel) {
    mjtNum pose_new_wedge[7];
    for (int j = 0; j < 7; j++) {
        pose_new_wedge[j] = object->initial_pose[j];
    }
    mju_copy(&mj_c->d->qpos[object->mju_id], pose_new_wedge, 7);

    if (zero_qvel) {
        mjtNum zero_qvel[6] = {0, 0, 0, 0, 0, 0};
        mju_copy(&mj_c->d->qvel[object->mju_id_qv], zero_qvel, 6);
    }
}

void mj_object_type_update(RigidObject *object,
                           ObjectVariables *object_variables,
                           mj_context *mj_c) {
    if (object_variables->state == OFFARENA) {
        mj_objects_to_initial_pose(object, mj_c, false);
    } else {
        vec3 mujoco_object_loc = coordinate_transfer(
            rig2mujoco_r, rig2mujoco_tv, object_variables->xyz);
        mjtNum z_axis[3] = {0, 0, 1};
        mjtNum new_wedge_pos[3] = {mujoco_object_loc.x / 1000,
                                   mujoco_object_loc.y / 1000,
                                   mujoco_object_loc.z / 1000};
        mjtNum new_wedge_quat[4];
        mju_axisAngle2Quat(new_wedge_quat, z_axis,
                           object_variables->rz - 3.14159);
        mjtNum pose_new_wedge[7] = {new_wedge_pos[0],  new_wedge_pos[1],
                                    new_wedge_pos[2],  new_wedge_quat[0],
                                    new_wedge_quat[1], new_wedge_quat[2],
                                    new_wedge_quat[3]};
        mju_copy(&mj_c->d->qpos[object->mju_id], pose_new_wedge, 7);
    }
}

void mj_ball_update(RigidObject *ball, ObjectVariables *ramp_variables,
                    ObjectVariables *object_variables, mj_context *mj_c) {
    mj_objects_to_initial_pose(ball, mj_c, true);
    if (object_variables->state == ONRAMP) {
        // object variable is relative to ramp, depends on the height
        vec3 ball_drop_rig_space = get_ball_drop_ramp_world(
            object_variables->xyz.z, ramp_variables->xyz, ramp_variables->rz);
        // std::cout << "here: " << ball_drop_rig_space.z << std::endl;
        vec3 mujoco_object_loc = coordinate_transfer(
            rig2mujoco_r, rig2mujoco_tv, ball_drop_rig_space);
        // std::cout << mujoco_object_loc.z << std::endl;

        mjtNum z_axis[3] = {0, 0, 1};
        mjtNum new_wedge_pos[3] = {mujoco_object_loc.x / 1000,
                                   mujoco_object_loc.y / 1000,
                                   mujoco_object_loc.z / 1000};
        mjtNum new_wedge_quat[4];
        mju_axisAngle2Quat(new_wedge_quat, z_axis,
                           object_variables->rz - 3.14159);
        mjtNum pose_new_wedge[7] = {new_wedge_pos[0],  new_wedge_pos[1],
                                    new_wedge_pos[2],  new_wedge_quat[0],
                                    new_wedge_quat[1], new_wedge_quat[2],
                                    new_wedge_quat[3]};
        mju_copy(&mj_c->d->qpos[ball->mju_id], pose_new_wedge, 7);
    } else if (object_variables->state == ONARENA) {
        vec3 mujoco_object_loc = coordinate_transfer(
            rig2mujoco_r, rig2mujoco_tv, object_variables->xyz);
        mjtNum z_axis[3] = {0, 0, 1};
        mjtNum new_wedge_pos[3] = {mujoco_object_loc.x / 1000,
                                   mujoco_object_loc.y / 1000,
                                   mujoco_object_loc.z / 1000};
        mjtNum new_wedge_quat[4];
        mju_axisAngle2Quat(new_wedge_quat, z_axis,
                           object_variables->rz - 3.14159);
        mjtNum pose_new_wedge[7] = {new_wedge_pos[0],  new_wedge_pos[1],
                                    new_wedge_pos[2],  new_wedge_quat[0],
                                    new_wedge_quat[1], new_wedge_quat[2],
                                    new_wedge_quat[3]};
        mju_copy(&mj_c->d->qpos[ball->mju_id], pose_new_wedge, 7);
    }
}

void trial_update_mj_objects(RobotRig *robot_rig, Trial *trial,
                             mj_context *mj_c) {
    for (int i = 0; i < 3; i++) {
        mj_object_type_update(&robot_rig->ramps[i], &trial->ramps[i], mj_c);
    }

    for (int i = 0; i < 3; i++) {
        mj_object_type_update(&robot_rig->obstacles[i], &trial->obstacles[i],
                              mj_c);
    }

    for (int i = 0; i < 3; i++) {
        mj_ball_update(&robot_rig->balls[i], &trial->ramps[i], &trial->balls[i],
                       mj_c);
    }

    for (int i = 0; i < 3; i++) {
        mj_ball_update(&robot_rig->give_balls[i], &trial->ramps[i],
                       &trial->give_balls[i], mj_c);
    }
}

#endif
