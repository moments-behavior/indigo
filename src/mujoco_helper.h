#include "mujoco.h"

void load_model(mjModel* &model)
{

    // load and compile model
    char error[1000] = "Could not load binary model";

    std::string full_path = "assets/2c349/full_scene.xml";
    model = mj_loadXML(full_path.c_str(), 0, error, 1000);

    if (!model)
        mju_error_s("Load model error: %s", error);

}