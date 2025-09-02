#pragma once
#include "fetch_curr_generated.h"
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
    default:
        return FC::ObjectState_OFFARENA;
    }
}
inline FC::ObjectType map_type_local_to_fc(ObjectType t) {
    switch (t) {
    case ObjectType::Ramp:
        return FC::ObjectType_Ramp;
    case ObjectType::Container:
        return FC::ObjectType_Container;
    case ObjectType::LongObstacle:
        return FC::ObjectType_LongObstacle;
    case ObjectType::Ball:
        return FC::ObjectType_Ball;
    case ObjectType::GiveBall:
        return FC::ObjectType_GiveBall;
    default:
        return FC::ObjectType_Ramp;
    }
}
inline TrialMode map_mode_fc_to_local(FC::TrialType m) {
    return (m == FC::TrialType_CloseLoop) ? CloseLoop : OpenLoop;
}
inline FC::TrialType map_mode_local_to_fc(TrialMode m) {
    return (m == CloseLoop) ? FC::TrialType_CloseLoop : FC::TrialType_OpenLoop;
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

void load_curriculum(Curriculum *curr, const std::string &curr_file_name,
                     bool merge_load);
bool save_curriculum(const Curriculum *curr, const std::string &out_file_name);
