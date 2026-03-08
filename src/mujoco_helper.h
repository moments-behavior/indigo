#pragma once
#include "mujoco.h"
#include <string>

struct mj_context {
    mjModel *m = NULL; // MuJoCo model
    mjvCamera cam;     // abstract camera
    mjvOption opt;     // visualization options
    mjvScene scn;      // abstract scene
    mjrContext con;    // custom GPU context
    mjData *d;
};

void my_controller(const mjModel *m, mjData *d);
void load_model(mjModel *&model, std::string model_path);
void initialize_mujoco_data(mj_context *mj_c, std::string model_path);
void deinitialize_mujoco(mj_context *mj_c);
void set_mujoco_scene(mj_context *mj_c);
void set_mujoco_camera(mj_context *mj_c);
void mujoco_update_render_scene(mj_context *mj_c, mjrRect &viewport);
void step_mujoco(mj_context *mj_c);
