#include "mujoco.h"

double joint_position[21]{0}; // last dimension for the gripper
mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
vec3 rig2mujoco_tv = {0, 0, 0};

void my_controller(const mjModel *m, mjData *d) {
    for (int i = 0; i < m->nu; i++) {
        d->ctrl[i] = joint_position[i];
    }
}

struct mj_context {
    mjModel *m = NULL; // MuJoCo model
    mjvCamera cam;     // abstract camera
    mjvOption opt;     // visualization options
    mjvScene scn;      // abstract scene
    mjrContext con;    // custom GPU context
    mjData *d;
    int cam_idx = -1;
    int num_fixed_cams = 0;
};

void load_model(mjModel *&model, std::string model_path) {

    // load and compile model
    char error[32];
    strcpy(error, "Could not load binary model");
    model = mj_loadXML(model_path.c_str(), 0, error, 1000);

    if (!model)
        mju_error_s("Load model error: %s", error);
}

void initialize_mujoco_data(mj_context *mj_c, std::string model_path,
                            int num_fixed_cams) {
    load_model(mj_c->m, model_path);
    mj_c->d = mj_makeData(mj_c->m);
    mj_c->num_fixed_cams = num_fixed_cams;
    mj_resetData(mj_c->m, mj_c->d);
    mj_forward(mj_c->m, mj_c->d);
}

void deinitialize_mujoco(mj_context *mj_c) {
    mjv_freeScene(&mj_c->scn);
    mjr_freeContext(&mj_c->con);

    // free MuJoCo model and data, deactivate
    mj_deleteData(mj_c->d);
    mj_deleteModel(mj_c->m);
}

void set_mujoco_scene(mj_context *mj_c) {

    // initialize visualization data structures
    mjv_defaultCamera(&mj_c->cam);
    mjv_defaultOption(&mj_c->opt);
    mjv_defaultScene(&mj_c->scn);
    mjr_defaultContext(&mj_c->con);
    mjv_makeScene(mj_c->m, &mj_c->scn, 1000); // space for 1000 objects
    mjr_makeContext(mj_c->m, &mj_c->con,
                    mjFONTSCALE_150); // model-specific context
}

void set_mujoco_camera(mj_context *mj_c, float distance) {
    mj_c->cam.distance = distance;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.elevation = -35;
}

void mujoco_update_render_scene(mj_context *mj_c, mjrRect &viewport) {
    mjv_updateScene(mj_c->m, mj_c->d, &mj_c->opt, NULL, &mj_c->cam, mjCAT_ALL,
                    &mj_c->scn);
    mjr_render(viewport, &mj_c->scn, &mj_c->con);
}

void step_mujoco(mj_context *mj_c, double dt) {
    mjtNum simstart = mj_c->d->time;
    while (mj_c->d->time - simstart < dt) {
        mj_step(mj_c->m, mj_c->d);
    }
}
