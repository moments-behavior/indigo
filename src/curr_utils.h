#pragma once
#include "fetch_curr_v1.h"
#include "robot_base.h"

namespace FC = FetchCurr::v1;

// Mapping helpers
inline ObjectState map_state_fc_to_local(FC::ObjectState s) {
    switch (s) {
    case FC::ObjectState_OFFARENA:
        return OFFARENA;
    case FC::ObjectState_ONARENA:
        return ONARENA;
    case FC::ObjectState_ONRAMP:
        return ONRAMP;
    case FC::ObjectState_ONRAMPFAKE:
        return ONRAMPFAKE;
    case FC::ObjectState_ONCONTAINER:
        return ONCONTAINER;
    case FC::ObjectState_ONLONGCONTAINER:
        return ONLONGCONTAINER;
    case FC::ObjectState_ONCONTAINERFAKE:
        return ONCONTAINERFAKE;
    default:
        return OFFARENA;
    }
}
inline FC::ObjectState map_state_local_to_fc(ObjectState s) {
    switch (s) {
    case OFFARENA:
        return FC::ObjectState_OFFARENA;
    case ONARENA:
        return FC::ObjectState_ONARENA;
    case ONRAMP:
        return FC::ObjectState_ONRAMP;
    case ONRAMPFAKE:
        return FC::ObjectState_ONRAMPFAKE;
    case ONCONTAINER:
        return FC::ObjectState_ONCONTAINER;
    case ONLONGCONTAINER:
        return FC::ObjectState_ONLONGCONTAINER;
    case ONCONTAINERFAKE:
        return FC::ObjectState_ONCONTAINERFAKE;
    default:
        return FC::ObjectState_OFFARENA;
    }
}

// Copy xyz + rz from FlatBuffer into our struct
inline void set_xyz_rz_from_fc(ObjectVariables &dst, const FC::Vec3 *p,
                               float rz) {
    if (!p)
        return;
    dst.xyz.x = p->x();
    dst.xyz.y = p->y();
    dst.xyz.z = p->z();
    dst.rz = rz;
}
void load_curriculum_v0(Curriculum *curr, std::string curr_file_name,
                        bool merge_load, bool obstacle_is_container);
void load_curriculum(Curriculum *curr, const std::string &curr_file_name,
                     bool merge_load, bool disable_lo);
bool save_curriculum(const Curriculum *curr, const std::string &out_file_name);
