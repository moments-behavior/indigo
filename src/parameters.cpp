#include "parameters.h"
#include "IconsForkAwesome.h"
#include "imgui.h"
#include "robot_base.h"

void draw_parameters_gui(Trial &interactive_trial, RobotRig *robot_rig,
                         mj_context &mj_c, Curriculum *curriculum,
                         int &selected_trial, std::string &trial_name) {
    ImGui::Begin("Planner");
    Trial *trial = &interactive_trial;
    char buf[64];
    strncpy(buf, trial_name.c_str(), sizeof(buf));
    buf[sizeof(buf) - 1] = '\0'; // ensure null termination

    if (ImGui::InputText("Trial name", buf, sizeof(buf))) {
        trial_name = buf;
        interactive_trial.name = trial_name;
    }

    if (ImGui::Button("Update Selected Trial")) {
        curriculum->exp_curr[selected_trial] = interactive_trial;
        initialize_fields_in_curriculum(curriculum);
        detect_active_obstacles(curriculum);
    }

    if (ImGui::Button("Create New Trial From")) {
        selected_trial++;
        int new_trial_idx = curriculum->exp_curr.size();
        if (interactive_trial.name.empty()) {
            interactive_trial.name = std::to_string(new_trial_idx);
        }
        curriculum->exp_curr.insert(
            curriculum->exp_curr.begin() + selected_trial, interactive_trial);
        initialize_fields_in_curriculum(curriculum);
        detect_active_obstacles(curriculum);
    }

    if (selected_trial != -1) {
        if (ImGui::Button("Delete Trial")) {
            curriculum->exp_curr.erase(curriculum->exp_curr.begin() +
                                       selected_trial);
            selected_trial--;
            if (selected_trial == -1) {
                selected_trial = 0;
            }
            interactive_trial = curriculum->exp_curr[selected_trial];
            initialize_fields_in_curriculum(curriculum);
            detect_active_obstacles(curriculum);
            trial_update_mj_objects(robot_rig, &interactive_trial, &mj_c);
        }
    }

    // if (ImGui::Button("Get ramp pose")) {
    //     mju_printMat(&mj_c.d->qpos[ramp_object.mju_id], 1,
    //     7);
    // }

    // if (ImGui::Button(ramp_object.mocap? "Stop mocap": "Start
    // mocap")) {
    //     ramp_object.mocap = !ramp_object.mocap;
    // }

    if (ImGui::Button("Mirror Selected Trial")) {
        Trial *trial_to_mirror = &curriculum->exp_curr[selected_trial];
        // swap left and right ramp
        ObjectVariables temp_object;
        memcpy((void *)&temp_object, (void *)&trial_to_mirror->ramps[0],
               sizeof(temp_object));
        memcpy((void *)&trial_to_mirror->ramps[0],
               (void *)&trial_to_mirror->ramps[2], sizeof(temp_object));
        memcpy((void *)&trial_to_mirror->ramps[2], (void *)&temp_object,
               sizeof(temp_object));

        if (trial_to_mirror->ramps[2].state == ONARENA) {
            trial_to_mirror->ramps[2].xyz.y = -trial_to_mirror->ramps[2].xyz.y;
            trial_to_mirror->ramps[2].rz = -trial_to_mirror->ramps[2].rz;
        }

        if (trial_to_mirror->ramps[0].state == ONARENA) {
            trial_to_mirror->ramps[0].xyz.y = -trial_to_mirror->ramps[0].xyz.y;
            trial_to_mirror->ramps[0].rz = -trial_to_mirror->ramps[0].rz;
        }

        // mirror the ball on the ramp
        memcpy((void *)&temp_object, (void *)&trial_to_mirror->balls[0],
               sizeof(temp_object));
        memcpy((void *)&trial_to_mirror->balls[0],
               (void *)&trial_to_mirror->balls[2], sizeof(temp_object));
        memcpy((void *)&trial_to_mirror->balls[2], (void *)&temp_object,
               sizeof(temp_object));

        trial_update_mj_objects(robot_rig, trial_to_mirror, &mj_c);
    }

    if (ImGui::Button("Mirror All")) {
        for (int i = 0; i < curriculum->exp_curr.size(); i++) {
            Trial *trial_to_mirror = &curriculum->exp_curr[i];
            // swap left and right ramp
            ObjectVariables temp_object;
            memcpy((void *)&temp_object, (void *)&trial_to_mirror->ramps[0],
                   sizeof(temp_object));
            memcpy((void *)&trial_to_mirror->ramps[0],
                   (void *)&trial_to_mirror->ramps[2], sizeof(temp_object));
            memcpy((void *)&trial_to_mirror->ramps[2], (void *)&temp_object,
                   sizeof(temp_object));

            if (trial_to_mirror->ramps[2].state == ONARENA) {
                trial_to_mirror->ramps[2].xyz.y =
                    -trial_to_mirror->ramps[2].xyz.y;
                trial_to_mirror->ramps[2].rz = -trial_to_mirror->ramps[2].rz;
            }

            if (trial_to_mirror->ramps[0].state == ONARENA) {
                trial_to_mirror->ramps[0].xyz.y =
                    -trial_to_mirror->ramps[0].xyz.y;
                trial_to_mirror->ramps[0].rz = -trial_to_mirror->ramps[0].rz;
            }

            // mirror the ball on the ramp
            memcpy((void *)&temp_object, (void *)&trial_to_mirror->balls[0],
                   sizeof(temp_object));
            memcpy((void *)&trial_to_mirror->balls[0],
                   (void *)&trial_to_mirror->balls[2], sizeof(temp_object));
            memcpy((void *)&trial_to_mirror->balls[2], (void *)&temp_object,
                   sizeof(temp_object));
        }
        if (selected_trial != -1) {
            trial_update_mj_objects(
                robot_rig, &curriculum->exp_curr[selected_trial], &mj_c);
        }
    }

    if (ImGui::Button(ICON_FK_ARROW_UP)) {
        if (selected_trial > 0) {
            Trial temp_trial = curriculum->exp_curr[selected_trial - 1];
            curriculum->exp_curr[selected_trial - 1] =
                curriculum->exp_curr[selected_trial];
            curriculum->exp_curr[selected_trial] = temp_trial;
            selected_trial--;
        }
    }

    ImGui::SameLine();

    if (ImGui::Button(ICON_FK_ARROW_DOWN)) {
        if (selected_trial < curriculum->exp_curr.size() - 1) {
            Trial temp_trial = curriculum->exp_curr[selected_trial + 1];
            curriculum->exp_curr[selected_trial + 1] =
                curriculum->exp_curr[selected_trial];
            curriculum->exp_curr[selected_trial] = temp_trial;
            selected_trial++;
        }
    }
    ImGui::SeparatorText("Parameters");

    ImGui::Checkbox("close_loop", &trial->is_close_loop);

    // === Robot selector ===
    static int robot_selected = 0; // 0..2
    const char *robot_labels[] = {"Robot 0", "Robot 1", "Robot 2"};
    ImGui::Combo("Robot", &robot_selected, robot_labels,
                 IM_ARRAYSIZE(robot_labels));
    const int idx = std::clamp(robot_selected, 0, 2);

    // --- Helpers for dropdowns ---
    auto DrawStateCombo2 = [](const char *label, int &state) -> bool {
        const char *opts[] = {"OFFARENA", "ONARENA"};
        int cur = (state == ONARENA) ? 1 : 0;
        if (ImGui::Combo(label, &cur, opts, IM_ARRAYSIZE(opts))) {
            state = (cur == 1) ? ONARENA : OFFARENA;
            return true;
        }
        return false;
    };

    auto DrawStateComboBall = [](const char *label, int &state) -> bool {
        const char *opts[] = {"OFFARENA",    "ONRAMP",  "ONRAMPFAKE",
                              "ONCONTAINER", "ONARENA", "ONLONGCONTAINER"};

        int cur = 0;
        switch (state) {
        case ONRAMP:
            cur = 1;
            break;
        case ONRAMPFAKE:
            cur = 2;
            break;
        case ONCONTAINER:
            cur = 3;
            break;
        case ONARENA:
            cur = 4;
            break;
        case ONLONGCONTAINER:
            cur = 5;
            break;
        default:
            cur = 0;
            break;
        }

        if (ImGui::Combo(label, &cur, opts, IM_ARRAYSIZE(opts))) {
            state = (cur == 1)   ? ONRAMP
                    : (cur == 2) ? ONRAMPFAKE
                    : (cur == 3) ? ONCONTAINER
                    : (cur == 4) ? ONARENA
                    : (cur == 5) ? ONLONGCONTAINER
                                 : OFFARENA;
            return true;
        }
        return false;
    };

    // --- Table layout ---
    if (ImGui::BeginTable(
            "ObjectsTable", 2,
            ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings |
                ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchProp)) {

        ImGui::TableSetupColumn("Object");
        ImGui::TableSetupColumn("State");
        ImGui::TableHeadersRow();

        // Ramp
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Ramp %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->ramps[idx].state;
            if (DrawStateCombo2("##r", state)) {
                trial->ramps[idx].state = static_cast<ObjectState>(state);
                if (state == ONARENA)
                    trial->ramps[idx].xyz = {0.0f, 0.0f, 73.0f};
                mj_object_type_update(&robot_rig->ramps[idx], trial->ramps[idx],
                                      &mj_c);

                if (state == OFFARENA) {
                    trial->balls[idx].state = OFFARENA;
                    mj_object_type_update(&robot_rig->balls[idx],
                                          trial->balls[idx], &mj_c);
                } else {
                    mj_ball_update(&robot_rig->balls[idx], &trial->ramps[idx],
                                   &trial->containers[idx],
                                   &trial->long_containers[idx],
                                   &trial->balls[idx], &mj_c);
                }
            }
        }

        // Container
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Container %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->containers[idx].state;
            if (DrawStateCombo2("##c", state)) {
                trial->containers[idx].state = static_cast<ObjectState>(state);
                if (state == ONARENA)
                    trial->containers[idx].xyz = {0.0f, 0.0f, 60.0f};
                mj_object_type_update(&robot_rig->containers[idx],
                                      trial->containers[idx], &mj_c);
            }
        }

        // Long Obstacle
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Long Obstacle %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->long_obstacles[idx].state;
            if (DrawStateCombo2("##lo", state)) {
                trial->long_obstacles[idx].state =
                    static_cast<ObjectState>(state);
                if (state == ONARENA)
                    trial->long_obstacles[idx].xyz = {0.0f, 0.0f, 105.0f};
                mj_object_type_update(&robot_rig->long_obstacles[idx],
                                      trial->long_obstacles[idx], &mj_c);
            }
        }

        // Long Container
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Long Container %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->long_containers[idx].state;
            if (DrawStateCombo2("##lc", state)) {
                trial->long_containers[idx].state =
                    static_cast<ObjectState>(state);
                if (state == ONARENA)
                    trial->long_containers[idx].xyz = {0.0f, 0.0f, 105.0f};
                mj_object_type_update(&robot_rig->long_containers[idx],
                                      trial->long_containers[idx], &mj_c);
            }
        }

        // Ball
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Ball %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->balls[idx].state;
            if (DrawStateComboBall("##b", state)) {
                trial->balls[idx].state = static_cast<ObjectState>(state);
                switch (state) {
                case ONRAMP:
                    trial->balls[idx].xyz = {0.0f, 0.0f, 100.0f};
                    break;
                case ONCONTAINER:
                    trial->balls[idx].xyz = {0.0f, 0.0f, 180.0f};
                    break;
                case ONARENA:
                    trial->balls[idx].xyz = {0.0f, 0.0f, 180.0f};
                    break;
                case ONLONGCONTAINER:
                    trial->balls[idx].xyz = {0.0f, 0.0f, 180.0f};
                    break;
                default:
                    break;
                }
                if (state == OFFARENA)
                    mj_object_type_update(&robot_rig->balls[idx],
                                          trial->balls[idx], &mj_c);
                else
                    mj_ball_update(&robot_rig->balls[idx], &trial->ramps[idx],
                                   &trial->containers[idx],
                                   &trial->long_containers[idx],
                                   &trial->balls[idx], &mj_c);
            }
        }

        // Give Ball
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("Give Ball %d", idx);
        ImGui::TableSetColumnIndex(1);
        {
            int state = trial->give_balls[idx].state;
            if (DrawStateCombo2("##gb", state)) {
                trial->give_balls[idx].state = static_cast<ObjectState>(state);
                if (state == ONARENA) {
                    trial->give_balls[idx].xyz = {0.0f, 0.0f, 180.0f};
                    mj_ball_update(&robot_rig->give_balls[idx],
                                   &trial->ramps[idx], &trial->containers[idx],
                                   &trial->long_containers[idx],
                                   &trial->give_balls[idx], &mj_c);
                } else {
                    mj_object_type_update(&robot_rig->give_balls[idx],
                                          trial->give_balls[idx], &mj_c);
                }
            }
        }

        ImGui::EndTable();
    }

    // ---- Sliders for ALL active objects (indices 0..2) ----
    if (ImGui::CollapsingHeader("Active Objects",
                                ImGuiTreeNodeFlags_DefaultOpen)) {

        for (int n = 0; n < 3; ++n) {
            // --- Ramp n ---
            if (interactive_trial.ramps[n].state == ONARENA) {
                ImGui::PushID(100 + n);
                ImGui::Text("Ramp %d", n);

                if (ImGui::SliderFloat("Ramp X",
                                       &interactive_trial.ramps[n].xyz.x, -700,
                                       700) ||
                    ImGui::SliderFloat("Ramp Y",
                                       &interactive_trial.ramps[n].xyz.y, -700,
                                       700) ||
                    ImGui::SliderFloat(
                        "Ramp Z", &interactive_trial.ramps[n].xyz.z, 0, 100)) {
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }

                f32 ramp_angle_deg = degrees(interactive_trial.ramps[n].rz);
                if (ImGui::SliderFloat("Ramp Angle", &ramp_angle_deg, -180,
                                       180)) {
                    interactive_trial.ramps[n].rz = radians(ramp_angle_deg);
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
                ImGui::PopID();
            }

            // --- Container n ---
            if (interactive_trial.containers[n].state == ONARENA) {
                ImGui::PushID(200 + n);
                ImGui::Text("Container %d", n);

                if (ImGui::SliderFloat("Container X",
                                       &interactive_trial.containers[n].xyz.x,
                                       -700, 700) ||
                    ImGui::SliderFloat("Container Y",
                                       &interactive_trial.containers[n].xyz.y,
                                       -700, 700) ||
                    ImGui::SliderFloat("Container Z",
                                       &interactive_trial.containers[n].xyz.z,
                                       0, 100)) {
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }

                f32 obstacle_angle_deg =
                    degrees(interactive_trial.containers[n].rz);
                if (ImGui::SliderFloat("Container Angle", &obstacle_angle_deg,
                                       -180, 180)) {
                    interactive_trial.containers[n].rz =
                        radians(obstacle_angle_deg);
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
                ImGui::PopID();
            }

            // --- long obstacle n ---
            if (interactive_trial.long_obstacles[n].state == ONARENA) {
                ImGui::PushID(500 + n);
                ImGui::Text("Long Obstacle %d", n);

                if (ImGui::SliderFloat(
                        "Long Obstacle X",
                        &interactive_trial.long_obstacles[n].xyz.x, -700,
                        700) ||
                    ImGui::SliderFloat(
                        "Long Obstacle Y",
                        &interactive_trial.long_obstacles[n].xyz.y, -700,
                        700) ||
                    ImGui::SliderFloat(
                        "Long Obstacle Z",
                        &interactive_trial.long_obstacles[n].xyz.z, 0, 100)) {
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }

                f32 obstacle_angle_deg =
                    degrees(interactive_trial.long_obstacles[n].rz);
                if (ImGui::SliderFloat("Long Obstacle Angle",
                                       &obstacle_angle_deg, -180, 180)) {
                    interactive_trial.long_obstacles[n].rz =
                        radians(obstacle_angle_deg);
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
                ImGui::PopID();
            }

            // --- long container n ---
            if (interactive_trial.long_containers[n].state == ONARENA) {
                ImGui::PushID(600 + n);
                ImGui::Text("Long Container %d", n);

                if (ImGui::SliderFloat(
                        "Long Container X",
                        &interactive_trial.long_containers[n].xyz.x, -700,
                        700) ||
                    ImGui::SliderFloat(
                        "Long Container Y",
                        &interactive_trial.long_containers[n].xyz.y, -700,
                        700) ||
                    ImGui::SliderFloat(
                        "Long Container Z",
                        &interactive_trial.long_containers[n].xyz.z, 0, 100)) {
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }

                f32 obstacle_angle_deg =
                    degrees(interactive_trial.long_containers[n].rz);
                if (ImGui::SliderFloat("Long Container Angle",
                                       &obstacle_angle_deg, -180, 180)) {
                    interactive_trial.long_containers[n].rz =
                        radians(obstacle_angle_deg);
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
                ImGui::PopID();
            }

            // --- Ball n ---
            if (interactive_trial.balls[n].state != OFFARENA) {
                ImGui::PushID(300 + n);
                ImGui::Text("Ball %d", n);

                const int ball_state = interactive_trial.balls[n].state;
                if (ball_state == ONRAMP) {
                    if (ImGui::SliderFloat("Ball Drop Height",
                                           &interactive_trial.balls[n].xyz.z, 0,
                                           110.05f)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                } else if (ball_state == ONARENA) {
                    if (ImGui::SliderFloat("Ball X",
                                           &interactive_trial.balls[n].xyz.x,
                                           -700, 700) ||
                        ImGui::SliderFloat("Ball Y",
                                           &interactive_trial.balls[n].xyz.y,
                                           -700, 700) ||
                        ImGui::SliderFloat("Ball Z",
                                           &interactive_trial.balls[n].xyz.z, 0,
                                           200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                } else if (ball_state == ONCONTAINER) {
                    if (ImGui::SliderFloat("Ball Drop Height",
                                           &interactive_trial.balls[n].xyz.z, 0,
                                           200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                } else if (ball_state == ONLONGCONTAINER) {
                    if (ImGui::SliderFloat("Ball Drop Height",
                                           &interactive_trial.balls[n].xyz.z, 0,
                                           200)) {
                        trial_update_mj_objects(robot_rig, &interactive_trial,
                                                &mj_c);
                    }
                }
                ImGui::PopID();
            }

            // --- Give Ball n ---
            if (interactive_trial.give_balls[n].state == ONARENA) {
                ImGui::PushID(400 + n);
                ImGui::Text("GiveBall %d", n);

                if (ImGui::SliderFloat("Ball X",
                                       &interactive_trial.give_balls[n].xyz.x,
                                       -700, 700) ||
                    ImGui::SliderFloat("Ball Y",
                                       &interactive_trial.give_balls[n].xyz.y,
                                       -700, 700) ||
                    ImGui::SliderFloat("Ball Z",
                                       &interactive_trial.give_balls[n].xyz.z,
                                       0, 200)) {
                    trial_update_mj_objects(robot_rig, &interactive_trial,
                                            &mj_c);
                }
                ImGui::PopID();
            }

            // Optional: a thin visual spacer between indices
            // ImGui::Dummy(ImVec2(0, 4));
        }
    }

    ImGui::Spacing();
    ImGui::Separator();

    if (ImGui::CollapsingHeader("Rig Objects",
                                ImGuiTreeNodeFlags_DefaultOpen)) {

        // --- Object picker ---
        static int type_current =
            0; // 0=Ramp, 1=Container, 2=LongObstacle, 3=LongContainer
        static int index_current = 0; // 0..2
        const char *type_labels[] = {"Ramp", "Container", "Long Obstacle",
                                     "Long Container"};
        ImGui::PushItemWidth(120);
        ImGui::Combo("Type", &type_current, type_labels,
                     IM_ARRAYSIZE(type_labels));
        ImGui::PopItemWidth();

        ImGui::SameLine();
        const char *items[] = {"0", "1", "2", "3"};
        ImGui::PushItemWidth(120);
        ImGui::Combo("Index", &index_current, items, IM_ARRAYSIZE(items));
        ImGui::PopItemWidth();

        // Resolve selected object
        RigidObject *selected_obj = nullptr;
        if (type_current == 0)
            selected_obj = &robot_rig->ramps[index_current];
        else if (type_current == 1)
            selected_obj = &robot_rig->containers[index_current];
        else if (type_current == 2)
            selected_obj = &robot_rig->long_obstacles[index_current];
        else
            selected_obj = &robot_rig->long_containers[index_current];

        // Helper: clamp tiny values and clear negative zero
        auto pretty0 = [](float v, float eps = 1e-4f) {
            if (fabsf(v) < eps)
                return 0.0f; // becomes +0.0f
            return v;
        };

        if (selected_obj && selected_obj->mju_id >= 0) {
            // qpos = [x y z qw qx qy qz]
            const mjtNum *q = &mj_c.d->qpos[selected_obj->mju_id];
            float px = pretty0((float)q[0]);
            float py = pretty0((float)q[1]);
            float pz = pretty0((float)q[2]);
            float qw = pretty0((float)q[3]);
            float qx = pretty0((float)q[4]);
            float qy = pretty0((float)q[5]);
            float qz = pretty0((float)q[6]);

            // One compact line: "x,y,z | qw,qx,qy,qz"
            char pose_buf[192];
            snprintf(pose_buf, sizeof(pose_buf),
                     "%.3f, %.3f, %.3f, %.4f, %.4f, %.4f, %.4f", px, py, pz, qw,
                     qx, qy, qz);

            ImGui::TextUnformatted("Pose (x,y,z,qw,qx,qy,qz)");
            ImGui::SameLine();
            ImGui::InputText("##pose", pose_buf, sizeof(pose_buf),
                             ImGuiInputTextFlags_ReadOnly);
            ImGui::SameLine();
            if (ImGui::SmallButton("Copy")) {
                ImGui::SetClipboardText(pose_buf);
            }
        } else {
            ImGui::TextDisabled("No valid object or invalid mju_id");
        }

        if (ImGui::Button("Dump Current Pose") ||
            ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_D,
                            ImGuiInputFlags_RouteGlobal)) {
            std::ostringstream oss;
            oss.setf(std::ios::fixed);
            oss << std::setprecision(8);

            for (int i = 0; i < mj_c.m->nq; ++i) {
                if (i > 0)
                    oss << ' ';
                oss << mj_c.d->qpos[i];
            }

            std::string qpos_str = oss.str();
            std::cout << qpos_str << std::endl;
        }

        {
            // Build (or refresh) the keyframe name list
            static int last_nkey = -1;
            static std::vector<std::string> key_names;
            static int selected_key = -1;

            if (last_nkey != mj_c.m->nkey) {
                key_names.clear();
                key_names.reserve(mj_c.m->nkey);
                for (int i = 0; i < mj_c.m->nkey; ++i) {
                    const char *nm = mj_id2name(mj_c.m, mjOBJ_KEY, i);
                    key_names.emplace_back(nm ? nm
                                              : ("key_" + std::to_string(i)));
                }
                last_nkey = mj_c.m->nkey;
                if (!key_names.empty())
                    selected_key = 0; // default to first key
            }

            // Getter for ImGui::Combo that works with std::vector<std::string>
            auto items_getter = [](void *data, int idx,
                                   const char **out_text) -> bool {
                auto *v = static_cast<std::vector<std::string> *>(data);
                if (idx < 0 || idx >= (int)v->size())
                    return false;
                *out_text = (*v)[idx].c_str();
                return true;
            };

            ImGui::SetNextItemWidth(180);
            int prev = selected_key;
            if (ImGui::Combo("Keyframe", &selected_key, items_getter,
                             (void *)&key_names, (int)key_names.size())) {
                // Selection changed -> apply the keyframe to the whole model
                if (selected_key >= 0) {
                    mj_resetDataKeyframe(mj_c.m, mj_c.d, selected_key);
                    // If you only want to set positions (not ctrl/vel), you can
                    // instead copy m->key_qpos slice to d->qpos and call
                    // mj_forward(...)
                }
            }
        }
    }
    ImGui::End();
}
