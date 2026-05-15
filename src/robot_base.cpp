#include "robot_base.h"
#include "global.h"
#include "math.h"

// floor near bumblebee side is lower, it is not a flat room
constexpr double ramp_floor_tcp[3][6] = {
    {-0.3451, 0.2484, -0.146, 0.0, -3.1414, 0.0},
    {-0.3451, 0.2484, -0.143, 0.0, -3.1414, 0.0},
    {0.3451, 0.2484, -0.144, 0.0, -3.1414, 0.0}};

// container obstacle, used for current container obstacle
constexpr double container_floor_tcp[3][6] = {
    {-0.572, 0.154103, -0.145, 0.0, -3.14139, 0.0},
    {-0.572, 0.154103, -0.143, 0.0, -3.14139, 0.0},
    {0.572, 0.154103, -0.143, 0.0, -3.14139, 0.0}};

// container that's shoter, but longer
double long_container_floor_tcp[3][6] = {
    {-0.563, 0.154103, -0.145, 0.0, -3.14139, 0.0},
    {-0.563, 0.154103, -0.143, 0.0, -3.14139, 0.0},
    {0.563, 0.154103, -0.143, 0.0, -3.14139, 0.0}};

// for long obstacle
constexpr double long_obstacle_floor_tcp[3][6] = {
    {-0.5237726420373136, 0.1555734293857295, -0.114, -0.043343354694275436,
     3.1407901206516984, -0.0037359443939340236},
    {-0.5237726420373136, 0.1555734293857295, -0.112, -0.043343354694275436,
     3.1407901206516984, -0.0037359443939340236},
    {0.5237726420373136, 0.1555734293857295, -0.112, -0.043343354694275436,
     3.1407901206516984, -0.0037359443939340236}};

// double obstacle_floor_tcp[3][6] = {
//     {-0.515, 0.154103, -0.161, 0.0, -3.14139, 0.0},
//     {-0.515, 0.154103, -0.159, 0.0, -3.14139, 0.0},
//     {0.515, 0.154103, -0.159, 0.0, -3.14139, 0.0}
// };

// for old obstacle that's 100mm in height
// double obstacle_floor_tcp[3][6] = {
//     {-0.5150, 0.1541, -0.1696, 0.0, -3.1414, 0.0},
//     {-0.5150, 0.1541, -0.1696, 0.0, -3.1414, 0.0},
//     {0.5150, 0.1541, -0.1696, 0.0, -3.1414, 0.0}};

// for small obstacle
// double obstacle_floor_tcp[3][6] = {
//     {-0.515058, 0.154103, -0.172675, 0.0, -3.1414, 0.0},
//     {-0.515058, 0.154103, -0.169675, 0.0, -3.1414, 0.0},
//     {0.515058, 0.154103, -0.171675, 0.0, -3.1414, 0.0}
// };

double long_obstacle_active_mujoco_init[3][7] = {
    {-1.301, -0.503, 0.195, 0.7175, 0, 0, -0.6965},
    {-0.498, 1.316, 0.195, 0.0096, 0, 0, -1.0000},
    {1.311, -0.503, 0.195, -0.7175, -0, 0, -0.6965}};

double long_container_active_mujoco_init[3][7] = {
    {-1.338, -0.522, 0.18, 0.707, 0.0, 0.0, -0.707},
    {-0.507, 1.324, 0.18, 0.0, 0, 0, -1.0},
    {1.333, -0.511, 0.18, -0.707, 0, 0, -0.707}};

double container_active_mujoco_init[3][7] = {
    {-1.338, -0.522, 0.18, 0.707, 0.0, 0.0, -0.707},
    {-0.507, 1.324, 0.18, 0.0, 0, 0, -1.0},
    {1.333, -0.511, 0.18, -0.707, 0, 0, -0.707}};

std::vector<std::filesystem::path>
scan_bin_files(const std::filesystem::path &input_dir) {
    std::vector<std::filesystem::path> bin_files;

    if (!std::filesystem::exists(input_dir) ||
        !std::filesystem::is_directory(input_dir))
        return bin_files;

    for (const auto &entry : std::filesystem::directory_iterator(input_dir)) {
        if (!entry.is_regular_file())
            continue;

        if (entry.path().extension() == ".bin") {
            bin_files.push_back(entry.path());
        }
    }

    return bin_files;
}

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

void detect_active_obstacles(Curriculum *curr) {
    // 1) Initialize to None
    curr->active_obstcle[0] = ActiveObstacle::None;
    curr->active_obstcle[1] = ActiveObstacle::None;
    curr->active_obstcle[2] = ActiveObstacle::None;

    int remaining = 3; // how many indices still undecided

    // 2) Scan trials; stop per-index after first non-NONE found
    for (const Trial &t : curr->exp_curr) {
        for (int i = 0; i < 3; ++i) {
            if (curr->active_obstcle[i] != ActiveObstacle::None)
                continue; // already decided for this index

            const bool container_on = (t.containers[i].state != OFFARENA);
            const bool long_container_on =
                (t.long_containers[i].state != OFFARENA);
            const bool long_obstacle_on =
                (t.long_obstacles[i].state != OFFARENA);

            // Priority rule: Container > LongContainer > LongObstacle
            if (container_on) {
                curr->active_obstcle[i] = ActiveObstacle::Container;
            } else if (long_container_on) {
                curr->active_obstcle[i] = ActiveObstacle::LongContainer;
            } else if (long_obstacle_on) {
                curr->active_obstcle[i] = ActiveObstacle::LongObstacle;
            }

            if (curr->active_obstcle[i] != ActiveObstacle::None) {
                if (--remaining == 0)
                    return; // all decided
            }
        }
        if (remaining == 0)
            break;
    }
}

void initialize_fields_in_curriculum(Curriculum *curr) {
    detect_active_obstacles(curr);
    curr->session_state = SessionIdle;
    curr->state = TR_IDLE;
    curr->start_from = 0;
    curr->which_trial = -1;
    curr->success = 0;
    curr->acc_reward = 0;

    // check how many balls needed per robot
    int balls_per_robot[3] = {0};
    for (size_t i = 0; i < curr->exp_curr.size(); i++) {
        Trial *trial = &curr->exp_curr[i];
        for (size_t robot_idx = 0; robot_idx < 3; robot_idx++) {
            if (trial->balls[robot_idx].state == ONARENA ||
                trial->balls[robot_idx].state == ONRAMP ||
                trial->balls[robot_idx].state == ONCONTAINER ||
                trial->balls[robot_idx].state == ONLONGCONTAINER) {
                balls_per_robot[robot_idx]++;
            }
        }
    }

    for (size_t robot_idx = 0; robot_idx < 3; robot_idx++) {
        curr->balls_per_robot[robot_idx] = balls_per_robot[robot_idx];
    }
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
    initialize_robot(&robot_rig->robots[0], "bumblebee", "192.168.23.33",
                     "192.168.56.101");
    initialize_robot(&robot_rig->robots[1], "optimus", "192.168.21.31",
                     "192.168.56.102");
    initialize_robot(&robot_rig->robots[2], "grimlock", "192.168.22.32",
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
        rigid_object->mujoco_initial_pose[i] =
            mj_c->d->qpos[rigid_object->mju_id + i];
    }
}

void initialize_mujoco_ball_qv(RigidObject *rigid_object, mj_context *mj_c,
                               int robot_id, int object_type_offset) {
    rigid_object->mju_id_qv = robot_id * 6 + object_type_offset;
}

int get_object_mj_offset(mj_context *mj_c, std::string start_object_name) {
    return mj_name2id(mj_c->m, mjOBJ_JOINT, start_object_name.c_str());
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
    ramp_xyz.z = 75.05f;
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
    vec3 marker_to_grap;
    if (robot_id == 0 || robot_id == 1) {
        marker_to_grap = {0.0f, -56.0f, 0.0f};
    } else if (robot_id == 2) {
        marker_to_grap = {0.0f, 56.0f, 0.0f};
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

// Same as set_robot_container_tcp but grabs from the perpendicular side
// (container's local +/-x axis) with the gripper yaw rotated 90°. Used for
// the ContainerSwap move so the gripper approaches from a side that doesn't
// block the rat's line of sight.
void set_robot_container_tcp_swap(vec3 container_pos, f32 container_rz,
                                  RobotData *robot_data, RobotTCP *robot_tcp,
                                  int robot_id) {
    mat3 rot = get_object_rotation_matrix(container_rz);
    vec3 marker_to_grap;
    if (robot_id == 0 || robot_id == 1) {
        marker_to_grap = {-56.0f, 0.0f, 0.0f};
    } else if (robot_id == 2) {
        marker_to_grap = {-56.0f, 0.0f, 0.0f};
    }
    vec3 grab_xyz = container_pos + rot * marker_to_grap;
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, grab_xyz) /
                     1000.0f;
    robot_tcp->rz =
        world2robot_rz_transfer_2c349(container_rz + M_PI_2, robot_data);
}

void set_next_container_tcp_swap(RigidObject *container,
                                 ObjectVariables *next_state_v,
                                 RobotData *robot_data, int robot_id) {
    // Note: unlike set_next_container_tcp, this does NOT update t_state.
    // The swap action handler reads t_state.xyz/rz to compute the pickup
    // TCP, so t_state must still reflect the BEFORE (current) position
    // when the handler runs. The state machine commits t_state to the
    // AFTER position in TR_REPOSITION_CONTAINERS once the action finishes.
    set_robot_container_tcp_swap(next_state_v->xyz, next_state_v->rz,
                                 robot_data, &container->robot_tcp, robot_id);
}

vec3 get_longcontainer_grab_pos_from_center(vec3 object_xyz,
                                            f32 container_angle, int robot_id) {
    mat3 ramp_rotation_matrix = get_object_rotation_matrix(container_angle);
    vec3 marker_to_grap;
    if (robot_id == 0 || robot_id == 1) {
        marker_to_grap = {0.0f, -50.0f, 0.0f};
    } else if (robot_id == 2) {
        marker_to_grap = {0.0f, 50.0f, 0.0f};
    }
    vec3 ramp_grab_xyz = object_xyz + ramp_rotation_matrix * marker_to_grap;
    return ramp_grab_xyz;
}

void set_robot_longcontainer_tcp(vec3 container_pos, f32 container_rz,
                                 RobotData *robot_data, RobotTCP *robot_tcp,
                                 int robot_id) {
    vec3 container_grab_pos = get_longcontainer_grab_pos_from_center(
        container_pos, container_rz, robot_id);
    robot_tcp->pos = coordinate_transfer(robot_data->rotation_matrix,
                                         robot_data->tvec, container_grab_pos) /
                     1000.0f;
    robot_tcp->rz = world2robot_rz_transfer_2c349(container_rz, robot_data);
}

void set_next_longcontainer_tcp(RigidObject *container,
                                ObjectVariables *next_ramp_state_v,
                                RobotData *robot_data, int robot_id) {
    set_robot_longcontainer_tcp(next_ramp_state_v->xyz, next_ramp_state_v->rz,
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

void set_next_container_ball_tcp(RigidObject *container, RigidObject *ball,
                                 ObjectVariables *ball_state_v,
                                 RobotData *robot_data) {
    vec3 ball_drop_pos = container->t_state.xyz;
    ball_drop_pos.z =
        ball_state_v->xyz
            .z; // assume ball in the center, might change this later
    set_robot_ball_tcp(ball_drop_pos, robot_data, &ball->robot_tcp);
    ball->t_state.xyz = ball_drop_pos;
}

f32 get_fx_to_marker(f32 fz, f32 marker_height) {
    f32 ramp_angle_in_radian = radians(26.57);
    return -(fz - marker_height) / tan(ramp_angle_in_radian);
}

vec3 get_ball_drop_ramp_world(f32 fz, vec3 ramp_pos, f32 ramp_rz) {
    f32 ramp_marker_height = 75.05;
    f32 fx_to_marker = get_fx_to_marker(fz, ramp_marker_height);
    // printf("fx_to_marker: %f\n", fx_to_marker);
    f32 fz_to_marker = fz - ramp_marker_height;
    // printf("fz_to_marker: %f\n", fz);

    vec3 ball_drop_pos =
        get_ball_drop_pos(fz_to_marker, fx_to_marker, ramp_pos, ramp_rz);
    // printf("Ball drop position: ");
    print_vec(ball_drop_pos);
    printf("\n");

    f32 height_offset = 19.5 + 15; // +12 + 28; // 3mm higher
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
        pose_new_wedge[j] = object->mujoco_curr_pose[j];
    }
    mju_copy(&mj_c->d->qpos[object->mju_id], pose_new_wedge, 7);

    if (zero_qvel) {
        mjtNum zero_qvel[6] = {0, 0, 0, 0, 0, 0};
        mju_copy(&mj_c->d->qvel[object->mju_id_qv], zero_qvel, 6);
    }
}

void intialize_mujoco_objects(RobotRig *robot_rig, mj_context &mj_c,
                              ActiveObstacle *active_obstcle) {
    int k_pose_size = 7;
    for (int i = 0; i < 3; ++i) {
        std::copy_n(robot_rig->ramps[i].mujoco_initial_pose, k_pose_size,
                    robot_rig->ramps[i].mujoco_curr_pose);
        std::copy_n(robot_rig->balls[i].mujoco_initial_pose, k_pose_size,
                    robot_rig->balls[i].mujoco_curr_pose);
        std::copy_n(robot_rig->give_balls[i].mujoco_initial_pose, k_pose_size,
                    robot_rig->give_balls[i].mujoco_curr_pose);

        std::copy_n(robot_rig->containers[i].mujoco_initial_pose, k_pose_size,
                    robot_rig->containers[i].mujoco_curr_pose);

        std::copy_n(robot_rig->long_obstacles[i].mujoco_initial_pose,
                    k_pose_size, robot_rig->long_obstacles[i].mujoco_curr_pose);

        std::copy_n(robot_rig->long_containers[i].mujoco_initial_pose,
                    k_pose_size,
                    robot_rig->long_containers[i].mujoco_curr_pose);

        if (active_obstcle[i] == ActiveObstacle::Container) {
            std::copy_n(container_active_mujoco_init[i], k_pose_size,
                        robot_rig->containers[i].mujoco_curr_pose);
        } else if (active_obstcle[i] == ActiveObstacle::LongObstacle) {
            std::copy_n(long_obstacle_active_mujoco_init[i], k_pose_size,
                        robot_rig->long_obstacles[i].mujoco_curr_pose);
        } else if (active_obstcle[i] == ActiveObstacle::LongContainer) {
            std::copy_n(long_container_active_mujoco_init[i], k_pose_size,
                        robot_rig->long_containers[i].mujoco_curr_pose);
        }
        // If ActiveObstacle::None, we keep the rig defaults already copied
        // above.

        mj_objects_to_initial_pose(&robot_rig->ramps[i], &mj_c, false);
        mj_objects_to_initial_pose(&robot_rig->containers[i], &mj_c, false);
        mj_objects_to_initial_pose(&robot_rig->balls[i], &mj_c, true);
        mj_objects_to_initial_pose(&robot_rig->give_balls[i], &mj_c, true);
        mj_objects_to_initial_pose(&robot_rig->long_obstacles[i], &mj_c, false);
        mj_objects_to_initial_pose(&robot_rig->long_containers[i], &mj_c,
                                   false);
    }
}

void mj_object_type_update(RigidObject *object,
                           ObjectVariables object_variables, mj_context *mj_c) {
    if (object_variables.state == OFFARENA) {
        mj_objects_to_initial_pose(object, mj_c, false);
    } else {
        vec3 mujoco_object_loc = coordinate_transfer(
            rig2mujoco_r, rig2mujoco_tv, object_variables.xyz);
        mjtNum z_axis[3] = {0, 0, 1};
        mjtNum new_wedge_pos[3] = {mujoco_object_loc.x / 1000,
                                   mujoco_object_loc.y / 1000,
                                   mujoco_object_loc.z / 1000};
        mjtNum new_wedge_quat[4];
        mju_axisAngle2Quat(new_wedge_quat, z_axis,
                           object_variables.rz - 3.14159);
        mjtNum pose_new_wedge[7] = {new_wedge_pos[0],  new_wedge_pos[1],
                                    new_wedge_pos[2],  new_wedge_quat[0],
                                    new_wedge_quat[1], new_wedge_quat[2],
                                    new_wedge_quat[3]};
        mju_copy(&mj_c->d->qpos[object->mju_id], pose_new_wedge, 7);
    }
}

void mj_ball_update(RigidObject *ball, ObjectVariables *ramp_variables,
                    ObjectVariables *container_variables,
                    ObjectVariables *longcontainer_variables,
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
    } else if (object_variables->state == ONCONTAINER) {
        vec3 ball_drop_rig_space = container_variables->xyz;
        ball_drop_rig_space.z = object_variables->xyz.z;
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
    } else if (object_variables->state == ONLONGCONTAINER) {
        vec3 ball_drop_rig_space = longcontainer_variables->xyz;
        ball_drop_rig_space.z = object_variables->xyz.z;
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
    }
}

void trial_update_mj_objects(RobotRig *robot_rig, Trial *trial,
                             mj_context *mj_c) {

    f32 offset = 10.0;
    for (int i = 0; i < 3; i++) {
        ObjectVariables obj_variables = trial->ramps[i];
        obj_variables.xyz.z = 125.0f / 2 + offset;
        mj_object_type_update(&robot_rig->ramps[i], obj_variables, mj_c);
    }

    for (int i = 0; i < 3; i++) {
        ObjectVariables obj_variables = trial->containers[i];
        obj_variables.xyz.z = 120.0f / 2 + offset;
        mj_object_type_update(&robot_rig->containers[i], obj_variables, mj_c);
    }

    for (int i = 0; i < 3; i++) {
        ObjectVariables obj_variables = trial->long_obstacles[i];
        obj_variables.xyz.z = 100.0f / 2 + offset;
        mj_object_type_update(&robot_rig->long_obstacles[i], obj_variables,
                              mj_c);
    }

    for (int i = 0; i < 3; i++) {
        ObjectVariables obj_variables = trial->long_containers[i];
        obj_variables.xyz.z = 150.0f / 2 + offset;
        mj_object_type_update(&robot_rig->long_containers[i], obj_variables,
                              mj_c);
    }

    for (int i = 0; i < 3; i++) {
        mj_ball_update(&robot_rig->balls[i], &trial->ramps[i],
                       &trial->containers[i], &trial->long_containers[i],
                       &trial->balls[i], mj_c);
    }

    for (int i = 0; i < 3; i++) {
        mj_ball_update(&robot_rig->give_balls[i], &trial->ramps[i],
                       &trial->containers[i], &trial->long_containers[i],
                       &trial->give_balls[i], mj_c);
    }
}

void initialize_default_scene_objects(RobotRig *robot_rig, mj_context *mj_c) {
    int ramp_offset = get_object_mj_offset(mj_c, "wedge_jnt_b");
    initialize_mujoco_object(&robot_rig->ramps[0], mj_c, 0, ramp_offset);
    initialize_mujoco_object(&robot_rig->ramps[1], mj_c, 1, ramp_offset);
    initialize_mujoco_object(&robot_rig->ramps[2], mj_c, 2, ramp_offset);

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            robot_rig->ramps[i].initial_robot_tcp[j] = ramp_floor_tcp[i][j];
        }
        robot_rig->ramps[i].gripper_grab_width = 140;
    }

    int obstacle_offset = ramp_offset + 3 * 7;
    initialize_mujoco_object(&robot_rig->containers[0], mj_c, 0,
                             obstacle_offset);
    initialize_mujoco_object(&robot_rig->containers[1], mj_c, 1,
                             obstacle_offset);
    initialize_mujoco_object(&robot_rig->containers[2], mj_c, 2,
                             obstacle_offset);

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            robot_rig->containers[i].initial_robot_tcp[j] =
                container_floor_tcp[i][j];
        }
        robot_rig->containers[i].gripper_grab_width = 50;
    }

    int ball_offset = ramp_offset + 6 * 7;
    initialize_mujoco_object(&robot_rig->balls[0], mj_c, 0, ball_offset);
    initialize_mujoco_object(&robot_rig->balls[1], mj_c, 1, ball_offset);
    initialize_mujoco_object(&robot_rig->balls[2], mj_c, 2, ball_offset);
    int ball_qv_offset = ramp_offset + 6 * 6;
    initialize_mujoco_ball_qv(&robot_rig->balls[0], mj_c, 0, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[1], mj_c, 1, ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->balls[2], mj_c, 2, ball_qv_offset);

    for (int i = 0; i < 3; i++) {
        robot_rig->balls[i].gripper_grab_width = 70;
    }

    int give_ball_offset = ramp_offset + 9 * 7;
    initialize_mujoco_object(&robot_rig->give_balls[0], mj_c, 0,
                             give_ball_offset);
    initialize_mujoco_object(&robot_rig->give_balls[1], mj_c, 1,
                             give_ball_offset);
    initialize_mujoco_object(&robot_rig->give_balls[2], mj_c, 2,
                             give_ball_offset);
    int give_ball_qv_offset = ramp_offset + 9 * 6;
    initialize_mujoco_ball_qv(&robot_rig->give_balls[0], mj_c, 0,
                              give_ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->give_balls[1], mj_c, 1,
                              give_ball_qv_offset);
    initialize_mujoco_ball_qv(&robot_rig->give_balls[2], mj_c, 2,
                              give_ball_qv_offset);
    for (int i = 0; i < 3; i++) {
        robot_rig->give_balls[i].gripper_grab_width = 50;
    }

    int long_obstacle = ramp_offset + 12 * 7;
    initialize_mujoco_object(&robot_rig->long_obstacles[0], mj_c, 0,
                             long_obstacle);
    initialize_mujoco_object(&robot_rig->long_obstacles[1], mj_c, 1,
                             long_obstacle);
    initialize_mujoco_object(&robot_rig->long_obstacles[2], mj_c, 2,
                             long_obstacle);

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            robot_rig->long_obstacles[i].initial_robot_tcp[j] =
                long_obstacle_floor_tcp[i][j];
        }
        robot_rig->long_obstacles[i].gripper_grab_width = 100;
    }

    int long_container = ramp_offset + 15 * 7;
    initialize_mujoco_object(&robot_rig->long_containers[0], mj_c, 0,
                             long_container);
    initialize_mujoco_object(&robot_rig->long_containers[1], mj_c, 1,
                             long_container);
    initialize_mujoco_object(&robot_rig->long_containers[2], mj_c, 2,
                             long_container);

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 6; j++) {
            robot_rig->long_containers[i].initial_robot_tcp[j] =
                long_container_floor_tcp[i][j];
        }
        robot_rig->long_containers[i].gripper_grab_width = 50;
    }
}

bool object_moved(ObjectVariables *current_state_v,
                  ObjectVariables *next_state_v) {
    if (is_close(current_state_v->xyz, next_state_v->xyz) &&
        fabs(current_state_v->rz - next_state_v->rz) < 1e-5) {
        return false;
    } else {
        return true;
    }
}

const char *active_obstcle_to_string(ActiveObstacle o) {
    switch (o) {
    case ActiveObstacle::None:
        return "None";
    case ActiveObstacle::Container:
        return "Container";
    case ActiveObstacle::LongObstacle:
        return "LongObstacle";
    case ActiveObstacle::LongContainer:
        return "LongContainer";
    default:
        return "?";
    }
}
