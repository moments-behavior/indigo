#include "curr_utils.h"
#include "fetch_curr_v0.h"
#include "fetch_curr_v1.h"
#include "robot_base.h"

void load_curriculum_v0(Curriculum *curr, std::string curr_file_name,
                        bool merge_load, bool obstacle_is_container) {

    if (!merge_load) {
        curr->exp_curr.clear();
    }

    std::ifstream infile;
    infile.open(curr_file_name, std::ios::binary | std::ios::in);
    infile.seekg(0, std::ios::end);
    int length = infile.tellg();
    infile.seekg(0, std::ios::beg);
    char *data = new char[length];
    infile.read(data, length);
    infile.close();
    std::cout << "load curriculum: " << curr_file_name << std::endl;

    std::string delimiter = "/";
    std::vector<std::string> tokenized_path =
        string_split(curr_file_name, delimiter);

    std::string last_element = tokenized_path.back();
    int pos = last_element.find(".");
    std::string curr_name = last_element.substr(0, pos);

    auto curr_flat = FetchCurr::GetCurr(data);
    auto trials = curr_flat->trials();
    int num_trials = trials->size();

    for (int i = 0; i < num_trials; i++) {
        Trial one_trial;
        auto trial_flat = trials->Get(i);

        if (merge_load) {
            one_trial.name = curr_name + "_" + trial_flat->name()->str();
        } else {
            one_trial.name = trial_flat->name()->str();
        }

        one_trial.is_close_loop = true;

        auto ramps_flat = trial_flat->ramps();
        for (int j = 0; j < 3; j++) {
            auto ramp_flat = ramps_flat->Get(j);
            if (ramp_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                one_trial.ramps[j].state = OFFARENA;
            } else {
                one_trial.ramps[j].state = ONARENA;
                one_trial.ramps[j].xyz.x = ramp_flat->xyz()->x();
                one_trial.ramps[j].xyz.y = ramp_flat->xyz()->y();
                one_trial.ramps[j].xyz.z = ramp_flat->xyz()->z();
                one_trial.ramps[j].rz = ramp_flat->rz();
            }
        }

        if (obstacle_is_container) {
            auto obstacles_flat = trial_flat->obstacles();
            for (int j = 0; j < 3; j++) {
                auto obstacle_flat = obstacles_flat->Get(j);
                if (obstacle_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                    one_trial.containers[j].state = OFFARENA;
                } else {
                    one_trial.containers[j].state = ONARENA;
                    one_trial.containers[j].xyz.x = obstacle_flat->xyz()->x();
                    one_trial.containers[j].xyz.y = obstacle_flat->xyz()->y();
                    one_trial.containers[j].xyz.z = obstacle_flat->xyz()->z();
                    one_trial.containers[j].rz = obstacle_flat->rz();
                }
            }
        } else {
            auto obstacles_flat = trial_flat->obstacles();
            for (int j = 0; j < 3; j++) {
                auto obstacle_flat = obstacles_flat->Get(j);
                if (obstacle_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                    one_trial.long_obstacles[j].state = OFFARENA;
                } else {
                    one_trial.long_obstacles[j].state = ONARENA;
                    one_trial.long_obstacles[j].xyz.x =
                        obstacle_flat->xyz()->x();
                    one_trial.long_obstacles[j].xyz.y =
                        obstacle_flat->xyz()->y();
                    one_trial.long_obstacles[j].xyz.z =
                        obstacle_flat->xyz()->z();
                    one_trial.long_obstacles[j].rz = obstacle_flat->rz();
                }
            }
        }

        auto balls_flat = trial_flat->balls();
        for (int j = 0; j < 3; j++) {
            auto ball_flat = balls_flat->Get(j);
            if (ball_flat->state() == FetchCurr::ObjectState_OFFARENA) {
                one_trial.balls[j].state = OFFARENA;
            } else if (ball_flat->state() == FetchCurr::ObjectState_ONRAMP) {
                one_trial.balls[j].state = ONRAMP;
                one_trial.balls[j].xyz.x = ball_flat->xyz()->x();
                one_trial.balls[j].xyz.y = ball_flat->xyz()->y();
                one_trial.balls[j].xyz.z = ball_flat->xyz()->z();
                one_trial.balls[j].rz = ball_flat->rz();
            } else {
                one_trial.balls[j].state = ONARENA;
                one_trial.balls[j].xyz.x = ball_flat->xyz()->x();
                one_trial.balls[j].xyz.y = ball_flat->xyz()->y();
                one_trial.balls[j].xyz.z = ball_flat->xyz()->z();
                one_trial.balls[j].rz = ball_flat->rz();
            }
        }

        auto give_balls_flat = trial_flat->give_balls();
        if (give_balls_flat != 0) {
            for (int j = 0; j < 3; j++) {
                auto give_ball_flat = give_balls_flat->Get(j);
                if (give_ball_flat->state() ==
                    FetchCurr::ObjectState_OFFARENA) {
                    one_trial.give_balls[j].state = OFFARENA;
                } else {
                    one_trial.give_balls[j].state = ONARENA;
                    one_trial.give_balls[j].xyz.x = give_ball_flat->xyz()->x();
                    one_trial.give_balls[j].xyz.y = give_ball_flat->xyz()->y();
                    one_trial.give_balls[j].xyz.z = give_ball_flat->xyz()->z();
                    one_trial.give_balls[j].rz = give_ball_flat->rz();
                }
            }
        }
        curr->exp_curr.push_back(one_trial);
    }

    if (!merge_load) {
        curr->name = curr_name;
    }

    initialize_fields_in_curriculum(curr);
}

void load_curriculum(Curriculum *curr, const std::string &curr_file_name,
                     bool merge_load, bool disable_lo) {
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

        // for backward compatible
        try {
            one_trial.is_close_loop = trial_flat->is_close_loop();

        } catch (...) {
            std::cout << "is_close_loop not defined, set to true by default."
                      << std::endl;
            one_trial.is_close_loop = true;
        }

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
                one_trial.ramps[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.ramps[rid], p, rz);
                break;
            case FC::ObjectType_Container:
                one_trial.containers[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.containers[rid], p, rz);
                break;
            case FC::ObjectType_LongObstacle:
                if (!disable_lo) {
                    one_trial.long_obstacles[rid].state =
                        map_state_fc_to_local(st);
                    set_xyz_rz_from_fc(one_trial.long_obstacles[rid], p, rz);
                }
                break;
            case FC::ObjectType_LongContainer:
                one_trial.long_containers[rid].state =
                    map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.long_containers[rid], p, rz);
                break;
            case FC::ObjectType_ContainerAfter:
                one_trial.containers_after[rid].state =
                    map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.containers_after[rid], p, rz);
                break;
            case FC::ObjectType_Ball:
                one_trial.balls[rid].state = map_state_fc_to_local(st);
                set_xyz_rz_from_fc(one_trial.balls[rid], p, rz);
                break;
            case FC::ObjectType_GiveBall:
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
            const auto &c = t.containers[rid];
            const auto &b = t.balls[rid];
            const auto &g = t.give_balls[rid];
            const auto &lo = t.long_obstacles[rid];
            const auto &lc = t.long_containers[rid];
            const auto &ca = t.containers_after[rid];

            {

                FC::Vec3 xyz(r.xyz.x, r.xyz.y, r.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_Ramp, rid,
                    map_state_local_to_fc(r.state), &xyz, r.rz));
            }

            {

                FC::Vec3 xyz(c.xyz.x, c.xyz.y, c.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_Container, rid,
                    map_state_local_to_fc(c.state), &xyz, c.rz));
            }

            {
                FC::Vec3 xyz(b.xyz.x, b.xyz.y, b.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_Ball, rid,
                    map_state_local_to_fc(b.state), &xyz, b.rz));
            }

            {
                FC::Vec3 xyz(g.xyz.x, g.xyz.y, g.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_GiveBall, rid,
                    map_state_local_to_fc(g.state), &xyz, g.rz));
            }

            {
                FC::Vec3 xyz(lo.xyz.x, lo.xyz.y, lo.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_LongObstacle, rid,
                    map_state_local_to_fc(lo.state), &xyz, lo.rz));
            }

            {
                FC::Vec3 xyz(lc.xyz.x, lc.xyz.y, lc.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_LongContainer, rid,
                    map_state_local_to_fc(lc.state), &xyz, lc.rz));
            }

            {
                FC::Vec3 xyz(ca.xyz.x, ca.xyz.y, ca.xyz.z);
                objs.push_back(FC::CreateObjectVariables(
                    fbb, FC::ObjectType_ContainerAfter, rid,
                    map_state_local_to_fc(ca.state), &xyz, ca.rz));
            }
        }

        auto name_off = fbb.CreateString(t.name);
        auto objs_vec = fbb.CreateVector(objs);
        auto trial_off =
            FC::CreateTrial(fbb, name_off, t.is_close_loop, objs_vec);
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
