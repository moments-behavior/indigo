#include "curr_utils.h"

void load_curriculum(Curriculum *curr, const std::string &curr_file_name,
                     bool merge_load) {
    if (!merge_load)
        curr->exp_curr.clear();

    std::ifstream ifs(curr_file_name, std::ios::binary);
    if (!ifs)
        return;
    ifs.seekg(0, std::ios::end);
    std::streamsize len = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    std::string buf(len, '\0');
    if (!ifs.read(buf.data(), len))
        return;

    std::string curr_name;
    {
        auto slash = curr_file_name.find_last_of("/\\");
        std::string last = (slash == std::string::npos)
                               ? curr_file_name
                               : curr_file_name.substr(slash + 1);
        auto dot = last.find_last_of('.');
        curr_name = (dot == std::string::npos) ? last : last.substr(0, dot);
    }

    const auto *curr_flat = FC::GetCurr(buf.data());
    if (!curr_flat || !curr_flat->trials())
        return;

    const auto *trials = curr_flat->trials();
    for (flatbuffers::uoffset_t i = 0; i < trials->size(); ++i) {
        Trial one_trial;
        const auto *trial_flat = trials->Get(i);

        one_trial.name =
            merge_load ? (curr_name + "_" +
                          (trial_flat->name()
                               ? trial_flat->name()->str()
                               : std::string("trial") + std::to_string(i)))
                       : (trial_flat->name()
                              ? trial_flat->name()->str()
                              : std::string("trial") + std::to_string(i));

        one_trial.mode = map_mode_fc_to_local(trial_flat->mode());

        const auto *objs = trial_flat->objects();
        if (!objs) {
            curr->exp_curr.push_back(one_trial);
            continue;
        }

        for (flatbuffers::uoffset_t obj_j = 0; obj_j < objs->size(); ++obj_j) {
            const auto *obj = objs->Get(obj_j);
            if (!obj)
                continue;

            const auto *p = obj->xyz();
            const float rz = obj->rz();
            const int rid = static_cast<int>(obj->robot_id());
            if (rid < 0 || rid >= 3)
                continue;

            const auto t = obj->type();
            const auto st = obj->state();

            switch (t) {
            case FC::ObjectType_Ramp:
                one_trial.ramps[rid].type = ObjectType::Ramp;
                one_trial.ramps[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.ramps[rid], p, rz);
                break;
            case FC::ObjectType_Container:
                one_trial.obstacles[rid].type = ObjectType::Container;
                one_trial.obstacles[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.obstacles[rid], p, rz);
                break;
            case FC::ObjectType_LongObstacle:
                one_trial.obstacles[rid].type = ObjectType::LongObstacle;
                one_trial.obstacles[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.obstacles[rid], p, rz);
                break;
            case FC::ObjectType_Ball:
                one_trial.balls[rid].type = ObjectType::Ball;
                one_trial.balls[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.balls[rid], p, rz);
                break;
            case FC::ObjectType_GiveBall:
                one_trial.give_balls[rid].type = ObjectType::GiveBall;
                one_trial.give_balls[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.give_balls[rid], p, rz);
                break;
            default:
                break;
            }
        }
        curr->exp_curr.push_back(one_trial);
    }
    if (!merge_load)
        curr->name = curr_name;
    initialize_fields_in_curriculum(curr);
}

bool save_curriculum(const Curriculum *curr, const std::string &out_file_name) {
    std::cout << out_file_name << std::endl;

    if (!curr)
        return false;

    flatbuffers::FlatBufferBuilder fbb;
    std::vector<flatbuffers::Offset<FC::Trial>> trial_offsets;
    trial_offsets.reserve(curr->exp_curr.size());

    for (const auto &t : curr->exp_curr) {
        std::vector<flatbuffers::Offset<FC::ObjectVariables>> objs;

        for (uint8_t rid = 0; rid < 3; ++rid) {
            const auto &r = t.ramps[rid];
            const auto &c = t.obstacles[rid];
            const auto &b = t.balls[rid];
            const auto &g = t.give_balls[rid];

            if (r.type == ObjectType::Ramp) {
                FC::Vec3 xyz(r.xyz.x, r.xyz.y, r.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, map_type_local_to_fc(r.type), rid,
                    map_state_local_to_fc(r.state), &xyz, r.rz));
            }
            if (c.type == ObjectType::Container ||
                c.type == ObjectType::LongObstacle) {
                FC::Vec3 xyz(c.xyz.x, c.xyz.y, c.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, map_type_local_to_fc(c.type), rid,
                    map_state_local_to_fc(c.state), &xyz, c.rz));
            }
            if (b.type == ObjectType::Ball) {
                FC::Vec3 xyz(b.xyz.x, b.xyz.y, b.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, map_type_local_to_fc(b.type), rid,
                    map_state_local_to_fc(b.state), &xyz, b.rz));
            }
            if (g.type == ObjectType::GiveBall) {
                FC::Vec3 xyz(g.xyz.x, g.xyz.y, g.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, map_type_local_to_fc(g.type), rid,
                    map_state_local_to_fc(g.state), &xyz, g.rz));
            }
        }

        auto name_off = fbb.CreateString(t.name);
        auto objs_vec = fbb.CreateVector(objs);
        auto trial_off = FC::CreateTrial(
            fbb, name_off, map_mode_local_to_fc(t.mode), objs_vec);
        trial_offsets.push_back(trial_off);
    }

    auto trials_vec = fbb.CreateVector(trial_offsets);
    auto curr_off = FC::CreateCurr(fbb, trials_vec);
    fbb.Finish(curr_off);

    std::ofstream ofs(out_file_name, std::ios::binary);
    if (!ofs)
        return false;
    ofs.write(reinterpret_cast<const char *>(fbb.GetBufferPointer()),
              fbb.GetSize());
    return static_cast<bool>(ofs);
}
