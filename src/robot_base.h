#pragma once
#include "global.h"
#include "json.hpp"
#include "math.h"
#include "mujoco_helper.h"
#include "robot_control.h"
#include <atomic>
#include <enet/enet.h>
#include <filesystem>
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
    ONRAMPFAKE = 3, // for distractor ramp ball
    ONCONTAINER = 4,
    ONLONGCONTAINER = 5,
    ONCONTAINERFAKE = 6 // for distractor container ball
};

struct ObjectVariables {
    ObjectState state = OFFARENA;
    vec3 xyz = {0.0, 0.0, 0.0}; // mm
    f32 rz = 0.0f;              // radian
};

struct RigidObject {
    ObjectVariables t_state;
    bool mocap = false;
    int mju_id;
    int mju_id_qv;
    float mujoco_initial_pose[7]; // initial mujoco pose
    float mujoco_curr_pose[7];    // initial mujoco pose
    double initial_robot_tcp[6];  // actionalble initial tcp
    int gripper_grab_width = 140;
    RobotTCP robot_tcp;          // future tcp in robot reference system
    double current_robot_tcp[6]; // actionable tcp
};

struct ThreadMessage {
    int action;
    RigidObject *object;
};

struct ShelterContext {
    bool offline = false;
    bool connected = false;
    bool entry_open = true;
    bool leave_ball_door_open = false;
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
};

struct RobotRig {
    u32 num_robots;
    RobotData robots[3];
    RigidObject ramps[3];
    RigidObject containers[3];
    RigidObject balls[3];
    RigidObject give_balls[3];
    RigidObject long_obstacles[3];
    RigidObject long_containers[3];
    int decrese_ball_counter[3];
    bool dispenser_close[3];
    int max_number_of_dispense_balls = 25;
};

struct Trial {
    std::string name;
    ObjectVariables ramps[3];
    ObjectVariables containers[3];
    ObjectVariables balls[3];
    ObjectVariables give_balls[3];
    ObjectVariables long_obstacles[3];
    ObjectVariables long_containers[3];
    ObjectVariables containers_after[3]; // post-ball-drop container target
    bool is_close_loop = true;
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
    TR_CLEAN,
    TR_EXIT,
    TR_OPEN_GRIPPER,
    TR_WAIT_ROBOT_MOVE_AWAY,
    TR_REPOSITION_CONTAINERS,
    TR_CLIMB_PRESENT, // ClimbTask: the chosen robot brings a ball to the target
    TR_CLIMB_HOLD,    // ClimbTask: holding it there for the rat
    TR_CLIMB_RELEASE  // ClimbTask: open the gripper and go home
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
    [TR_CLEAN] = "TR_CLEN",
    [TR_EXIT] = "TR_EXIT",
    [TR_OPEN_GRIPPER] = "TR_OPEN_GRIPPER",
    [TR_WAIT_ROBOT_MOVE_AWAY] = "TR_WAIT_ROBOT_MOVE_AWAY",
    [TR_REPOSITION_CONTAINERS] = "TR_REPOSITION_CONTAINERS",
    [TR_CLIMB_PRESENT] = "TR_CLIMB_PRESENT",
    [TR_CLIMB_HOLD] = "TR_CLIMB_HOLD",
    [TR_CLIMB_RELEASE] = "TR_CLIMB_RELEASE"};

enum SessionState { SessionIdle, CurriculumLoaded, SessionRunning };

enum CurrMode {
    SingleBallTrain,
    RampBallTrain,
    Automatic,
    ContainerTask,
    ClimbTask
};

enum class ActiveObstacle { None, Container, LongObstacle, LongContainer };

const char *active_obstcle_to_string(ActiveObstacle o);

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
    int reward_omit = 0;
    int miss_in_a_row = 0;
    float acc_reward = 0;
    int balls_per_robot[3];
    std::thread *thread;
    std::vector<Trial> exp_curr;
    std::string name;
    ActiveObstacle active_obstcle[3] = {ActiveObstacle::None};
    // ClimbTask: where the ball is held (arena frame, mm; z above the arena
    // top) and the robot that holds it.
    vec3 climb_target = {0.0f, 0.0f, 150.0f};
    int climb_robot = -1;
};

std::vector<std::filesystem::path>
scan_bin_files(const std::filesystem::path &input_dir);
void prepare_application_folders(std::string indigo_root_dir_str);
void initialize_fields_in_curriculum(Curriculum *curr);
vec3 coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord);
void initialize_robot(RobotData *robot, std::string name, std::string ip,
                      std::string offline_ip);
void initialize_robot_rig_2c349(RobotRig *robot_rig);
void initialize_mujoco_object(RigidObject *rigid_object, mj_context *mj_c,
                              int robot_id, int object_type_offset);
void initialize_mujoco_ball_qv(RigidObject *rigid_object, mj_context *mj_c,
                               int robot_id, int object_type_offset);
int get_object_mj_offset(mj_context *mj_c, std::string start_object_name);
void load_robot_configs(RobotRig *robot_rig, const char *folder_name);
mat3 get_object_rotation_matrix(f32 ramp_angle);
vec3 get_ramp_grab_pos_from_marker(vec3 object_xyz, f32 ramp_angle);
vec3 get_ball_drop_pos(f32 fz, f32 fx, vec3 ramp_xyz, f32 ramp_orien);
vec3 inverse_coordinate_transfer(mat3 rotation_matrix, vec3 tv, vec3 coord);
f32 world2robot_rz_transfer_2c349(f32 world_angle, RobotData *robot_data);
vec3 get_container_grab_pos_from_center(vec3 object_xyz, f32 container_angle,
                                        int robot_id);
void set_robot_container_tcp(vec3 container_pos, f32 container_rz,
                             RobotData *robot_data, RobotTCP *robot_tcp,
                             int robot_id);
void set_next_container_tcp(RigidObject *container,
                            ObjectVariables *next_ramp_state_v,
                            RobotData *robot_data, int robot_id);
void set_robot_ramp_tcp(vec3 ramp_pos, f32 ramp_rz, RobotData *robot_data,
                        RobotTCP *robot_tcp);
void set_robot_obstacle_tcp(vec3 pos, f32 rz, RobotData *robot_data,
                            RobotTCP *robot_tcp);
void set_robot_ball_tcp(vec3 pos, RobotData *robot_data, RobotTCP *robot_tcp);
void set_robot_ball_tcp_rotated(vec3 pos, f32 rz, RobotData *robot_data,
                                RobotTCP *robot_tcp);
void set_next_container_ball_tcp(RigidObject *container, RigidObject *ball,
                                 ObjectVariables *ball_state_v,
                                 RobotData *robot_data);
f32 get_fx_to_marker(f32 fz, f32 marker_height);
vec3 get_ball_drop_ramp_world(f32 fz, vec3 ramp_pos, f32 ramp_rz);
void set_ramp_ball_drop_tcp(f32 fz, vec3 ramp_pos, f32 ramp_rz,
                            RobotData *robot_data, RobotTCP *robot_tcp,
                            f32 ramp_rz_robot);
void set_next_ramp_tcp(RigidObject *ramp, ObjectVariables *next_ramp_state_v,
                       RobotData *robot_data);
void set_next_ramp_ball_tcp(RigidObject *ramp, RigidObject *ball,
                            ObjectVariables *ball_state_v,
                            RobotData *robot_data);
void set_next_obstacle_tcp(RigidObject *obstacle,
                           ObjectVariables *next_object_state_v,
                           RobotData *robot_data);
void set_next_ball_tcp(RigidObject *ball, ObjectVariables *next_object_state_v,
                       RobotData *robot_data);
void set_next_longcontainer_tcp(RigidObject *container,
                                ObjectVariables *next_ramp_state_v,
                                RobotData *robot_data, int robot_id);
void mj_objects_to_initial_pose(RigidObject *object, mj_context *mj_c,
                                bool zero_qvel);
void mj_object_type_update(RigidObject *object,
                           ObjectVariables object_variables, mj_context *mj_c);
void mj_ball_update(RigidObject *ball, ObjectVariables *ramp_variables,
                    ObjectVariables *container_variables,
                    ObjectVariables *longcontainer_variables,
                    ObjectVariables *object_variables, mj_context *mj_c);
void trial_update_mj_objects(RobotRig *robot_rig, Trial *trial,
                             mj_context *mj_c);
void initialize_default_scene_objects(RobotRig *robot_rig, mj_context *mj_c);
bool object_moved(ObjectVariables *current_state_v,
                  ObjectVariables *next_state_v);
void intialize_mujoco_objects(RobotRig *robot_rig, mj_context &mj_c,
                              ActiveObstacle *active_obstcle);
void detect_active_obstacles(Curriculum *curr);
