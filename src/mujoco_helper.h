#include "mujoco.h"

double joint_position[21]{0};  // last dimension for the gripper 
mat3 rig2mujoco_r = {0, -1, 0, 1, 0, 0, 0, 0, 1};
vec3 rig2mujoco_tv = {0, 0, 350};


void my_controller(const mjModel* m, mjData* d)
{
    for (int i=0; i<m->nu; i++) {
        d->ctrl[i] = joint_position[i];
    }
}

struct mj_context
{    
    mjModel* m = NULL;                  // MuJoCo model
    mjvCamera cam;                      // abstract camera
    mjvOption opt;                      // visualization options
    mjvScene scn;                       // abstract scene
    mjrContext con;                     // custom GPU context
    mjData *d;
};

// load model from XML file
void load_model(mjModel* &model)
{

    // load and compile model
    char error[1000] = "Could not load binary model";

    std::string full_path = "assets/2w330/full_scene.xml";
    model = mj_loadXML(full_path.c_str(), 0, error, 1000);

    if (!model)
        mju_error_s("Load model error: %s", error);

}


void initialize_mujoco_data(mj_context* mj_c) 
{
    load_model(mj_c->m);                    // parse XML model file and create mjModel
    mj_c->d = mj_makeData(mj_c->m);         // allocatte data corresponding to a model
    mj_resetData(mj_c->m, mj_c->d);         // reset data to defaults
    mj_forward(mj_c->m, mj_c->d);           // forward dynamics, but do no integrate in time
}

// initialize visualization data structures
void set_mujoco_scene(mj_context* mj_c) 
{   
    mjv_defaultCamera(&mj_c->cam);
    mjv_defaultOption(&mj_c->opt);
    mjv_defaultScene(&mj_c->scn);
    mjr_defaultContext(&mj_c->con);
    mjv_makeScene(mj_c->m, &mj_c->scn, 2000);    // space for 1000 objects
    mjr_makeContext(mj_c->m, &mj_c->con, mjFONTSCALE_150);   // model-specific context
}

// initialize abstract camera?
void set_mujoco_camera(mj_context* mj_c)
{
    mj_c->cam.distance = 5;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.lookat[0] = 0;
    mj_c->cam.elevation = -35;
}

void mujoco_update_render_scene(mj_context* mj_c, mjrRect& viewport)
{
    mjv_updateScene(mj_c->m, mj_c->d, &mj_c->opt, NULL, &mj_c->cam, mjCAT_ALL, &mj_c->scn);
    mjr_render(viewport, &mj_c->scn, &mj_c->con);
}

// advance simulation
void step_mujoco(mj_context* mj_c)
{
    mjtNum simstart = mj_c->d->time;
    // umm,
    while(mj_c->d->time - simstart < 1.0/60.0 )
    {
        mj_step(mj_c->m, mj_c->d); // advance simulation at 60 Hz
    }
}

