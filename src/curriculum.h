#ifndef CURRICULUM
#define CURRICULUM
#include <fstream>
#include "math.h"
#include "json.hpp"
using json = nlohmann::json;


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
