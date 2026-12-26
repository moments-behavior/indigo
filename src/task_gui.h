#ifndef TASKGUI
#define TASKGUI
#include "imgui.h"
#include "imgui_internal.h"
#include "js_helper.h"
#include "network.h"
#include "climb.h"
#include "robot_base.h"
#include "task_state_machine.h"
#include <ios>
#include <sstream>
#include <thread>

static double last_y_press_time = -1000.0; // persists across frames
static bool is_valid_y_press(JoystickState *joystick_state,
                             Curriculum *curriculum, double &last_y_press_time,
                             double debounce_seconds = 0.2) {
    double now = ImGui::GetTime();
    bool y_pressed =
        joystick_state->evt_queued && joystick_state->btn_id == JS_BTN_Y;
    bool debounce_ok = (now - last_y_press_time > debounce_seconds);
    bool mode_ok = (curriculum->curr_mode == SingleBallTrain);

    if (y_pressed) {
        // Consume the event regardless
        joystick_state->evt_queued = false;
        joystick_state->btn_id = JS_BTN_NULL;

        if (mode_ok && debounce_ok) {
            last_y_press_time = now;
            return true;
        }
    }
    return false;
}

static void fetch_reaction_gui(Curriculum *curriculum,
                               ShelterContext &shelter_context, bool give_ball,
                               std::shared_ptr<spdlog::logger> my_logger,
                               JoystickState *joystick_state,
                               TSQueue<NetCmd> *netq) {
    ImGui::Separator();
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(0.0f, 0.5f, 0.0f, 1.0f)); // normal
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(0.1f, 0.7f, 0.1f, 1.0f)); // hovered
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(0.0f, 0.3f, 0.0f, 1.0f)); // active

    ImGui::Dummy(ImVec2(0.0f, 20.0f));

    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "Success");

    bool valid_Y_press =
        (curriculum->curr_mode == SingleBallTrain &&
         joystick_state->evt_queued && joystick_state->btn_id == JS_BTN_Y);

    if (ImGui::Button("Reward 100ul & all##success") ||
        is_valid_y_press(joystick_state, curriculum, last_y_press_time)) {
        curriculum->acc_reward += 0.1;
        curriculum->miss_in_a_row = 0;
        my_logger->info("Reward 100ul & all##success");
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet

        if (!shelter_context.offline) {
            if (curriculum->play_sound) {
                shelter_sound(*netq);
            }
            shelter_dispense_ul(*netq, 100);
            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }
        if (curriculum->which_trial != -1) {
            curriculum->success++;
        }
        joystick_state->evt_queued = false;
        joystick_state->btn_id = JS_BTN_NULL;
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reward 200ul & all##success") ||
        is_valid_y_press(joystick_state, curriculum, last_y_press_time)) {
        my_logger->info("Reward 200ul & all##success");
        curriculum->acc_reward += 0.2;
        curriculum->miss_in_a_row = 0;
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        if (!shelter_context.offline) {
            if (curriculum->play_sound) {
                shelter_sound(*netq);
            }
            shelter_dispense_ul(*netq, 200);
            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }
        if (curriculum->which_trial != -1) {
            curriculum->success++;
        }
        joystick_state->evt_queued = false;
        joystick_state->btn_id = JS_BTN_NULL;
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::SameLine();

    if (ImGui::Button("Reward 300ul & all##success") ||
        is_valid_y_press(joystick_state, curriculum, last_y_press_time)) {
        my_logger->info("Reward 300ul & all##success");
        curriculum->acc_reward += 0.2;
        curriculum->miss_in_a_row = 0;
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet

        if (!shelter_context.offline) {
            if (curriculum->play_sound) {
                shelter_sound(*netq);
            }
            shelter_dispense_ul(*netq, 300);
            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }
        if (curriculum->which_trial != -1) {
            curriculum->success++;
        }
        joystick_state->evt_queued = false;
        joystick_state->btn_id = JS_BTN_NULL;
        curriculum->state = TR_SELECT_TRIAL;
    }

    ImGui::PopStyleColor(3);
    ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Fail");
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(0.6f, 0.0f, 0.0f, 1.0f)); // normal
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(0.8f, 0.1f, 0.1f, 1.0f)); // hovered
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(0.4f, 0.0f, 0.0f, 1.0f)); // active

    if (ImGui::Button("Reward 100ul & all##fail")) {
        curriculum->acc_reward += 0.1;
        curriculum->miss_in_a_row = 0;
        my_logger->info("Reward 100ul & all##fail");
        if (!shelter_context.offline) {
            if (curriculum->play_sound) {
                shelter_sound(*netq);
            }
            shelter_dispense_ul(*netq, 100);

            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }
        if (curriculum->which_trial != -1) {
            curriculum->fail++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(3);
    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(0.6f, 0.1f, 0.0f, 1.0f)); // normal
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(0.8f, 0.2f, 0.0f, 1.0f)); // hover
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(0.4f, 0.0f, 0.0f, 1.0f)); // active
    if (ImGui::Button("Reward 50ul & all##fail")) {
        curriculum->acc_reward += 0.05;
        curriculum->miss_in_a_row += 1;
        my_logger->info("Reward 50ul & all##fail");
        if (!shelter_context.offline) {
            if (curriculum->play_sound) {
                shelter_sound(*netq);
            }
            shelter_dispense_ul(*netq, 50);

            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }

        if (curriculum->which_trial != -1) {
            curriculum->fail++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(3);
    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.2f, 0.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(0.8f, 0.3f, 0.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(0.5f, 0.1f, 0.0f, 1.0f));
    if (ImGui::Button("CloseDoor/BallDoor##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor/BallDoor##fail");
        curriculum->reward_omit += 1;
        curriculum->miss_in_a_row = 0;
        if (!shelter_context.offline) {
            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
            if (!shelter_context.leave_ball_door_open) {
                shelter_ball_door_toggle(*netq);
            }
        }

        if (curriculum->which_trial != -1) {
            curriculum->fail++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(3);

    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImVec4(0.6f, 0.3f, 0.0f, 1.0f)); // normal
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          ImVec4(0.8f, 0.4f, 0.0f, 1.0f)); // hovered
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                          ImVec4(0.4f, 0.2f, 0.0f, 1.0f)); // active
    if (ImGui::Button("CloseDoor##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor##fail");
        curriculum->reward_omit += 1;
        curriculum->miss_in_a_row = 0;
        if (!shelter_context.offline) {
            if (shelter_context.entry_open) {
                shelter_entry_door_close(*netq);
                shelter_context.entry_open = false;
            }
        }
        if (curriculum->which_trial != -1) {
            curriculum->fail++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(3);

    ImGui::SameLine();
    if (give_ball) {
        ImGui::PushStyleColor(ImGuiCol_Button,
                              ImVec4(0.6f, 0.4f, 0.0f, 1.0f)); // normal
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                              ImVec4(0.8f, 0.5f, 0.1f, 1.0f)); // hovered
        ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                              ImVec4(0.5f, 0.3f, 0.0f, 1.0f)); // active

        if (ImGui::Button("GiveBall##fail")) {
            my_logger->info("GiveBall##fail");
            curriculum->state = TR_GIVE_BALL;
        }
        ImGui::PopStyleColor(3);
    }

    ImGui::Separator();
    ImGui::Dummy(ImVec2(0.0f, 20.0f));

    if (ImGui::Button("EndSession")) {
        my_logger->info("EndSession");
        curriculum->state = TR_EXIT;
        curriculum->thread->join();
        curriculum->session_state = SessionIdle;
        curriculum->which_trial = -1;
        curriculum->start_from = 0;
    }
}

static void selectable_progress_bar(const char *id, const char *label,
                                    int &value, int max_value, ImVec2 size) {
    ImVec2 pos = ImGui::GetCursorScreenPos();
    ImDrawList *draw_list = ImGui::GetWindowDrawList();

    ImGui::PushID(id);
    ImGui::InvisibleButton("##bar", size);
    bool is_hovered = ImGui::IsItemHovered();
    bool is_active = ImGui::IsItemActive();

    // Mouse interaction → update integer value (min = 1)
    if (is_active && ImGui::IsMouseDown(0)) {
        ImVec2 mouse = ImGui::GetIO().MousePos;
        float local_x = mouse.x - pos.x;
        float fraction = ImClamp(local_x / size.x, 0.0f, 1.0f);
        value = static_cast<int>(roundf(fraction * (max_value - 1))) + 1;
    }

    value = ImClamp(value, 1, max_value);

    float fill_fraction =
        ImClamp(static_cast<float>(value) / max_value, 0.0f, 1.0f);
    float bar_width = fill_fraction * size.x;

    ImU32 fill_color;

    // Yellow warning for low value
    if (value < 5)
        fill_color = IM_COL32(255, 220, 0, 255); // bright yellow
    else
        fill_color = IM_COL32(50, 150, 255, 255); // normal blue

    if (is_hovered)
        fill_color = (value < 5) ? IM_COL32(255, 240, 50, 255)
                                 : IM_COL32(80, 180, 255, 255);

    if (is_active)
        fill_color = (value < 5) ? IM_COL32(220, 200, 0, 255)
                                 : IM_COL32(30, 120, 220, 255);

    draw_list->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y),
                             IM_COL32(50, 50, 50, 255));
    draw_list->AddRectFilled(pos, ImVec2(pos.x + bar_width, pos.y + size.y),
                             fill_color);
    draw_list->AddRect(pos, ImVec2(pos.x + size.x, pos.y + size.y),
                       IM_COL32(255, 255, 255, 255));

    char buf[32];
    snprintf(buf, sizeof(buf), "%s: %d / %d", label, value, max_value);
    ImVec2 text_size = ImGui::CalcTextSize(buf);
    ImVec2 text_pos = ImVec2(pos.x + (size.x - text_size.x) * 0.5f,
                             pos.y + (size.y - text_size.y) * 0.5f);
    draw_list->AddText(text_pos, IM_COL32_WHITE, buf);
    ImGui::SetCursorScreenPos(ImVec2(pos.x, pos.y + size.y));
    ImGui::PopID();
}

// ClimbTask: choose where a robot holds the ball. The map is the arena seen
// from above as the Scene view shows it (MuJoCo's axes: bumblebee left,
// grimlock right, optimus at the top, the shelter at the bottom), so across is
// the rig's y and up is the rig's -x. It is coloured by the robot that
// would hold a ball there at the chosen height; dark where none can. Click or
// drag on it, or use the sliders. Present Ball is refused where no active robot
// reaches.
static void climb_target_gui(Curriculum *curriculum, RobotRig *robot_rig) {
    static const char *names[3] = {"Bumblebee", "Optimus", "Grimlock"};
    static const ImU32 colours[3] = {IM_COL32(215, 170, 40, 255),
                                     IM_COL32(210, 60, 60, 255),
                                     IM_COL32(80, 175, 90, 255)};
    const float half = 914.0f; // the arena is 1828 mm square
    vec3 *t = &curriculum->climb_target;

    ImGui::Separator();
    ImGui::Text("Climb Task: ball position (mm)");
    // world x and y, as in the curriculum files; on the map (drawn like the
    // Scene view) +x points down and +y right, as its arrows show
    ImGui::SliderFloat("X##climb", &t->x, -half, half, "%.0f");
    ImGui::SliderFloat("Y##climb", &t->y, -half, half, "%.0f");
    ImGui::SliderFloat("Height##climb", &t->z, 50.0f, 500.0f, "%.0f");

    // The map, recomputed when the height or the robots change.
    const int cells = 46;
    static uint8_t map[cells][cells]; // robot index + 1; 0 = none
    static float map_z = -1.0f;
    static bool map_active[3];
    ClimbReach here = climb_reach(robot_rig, *t);
    bool robots_changed = false;
    for (int i = 0; i < 3; i++)
        robots_changed |= map_active[i] != here.active[i];
    if (map_z != t->z || robots_changed) {
        for (int i = 0; i < 3; i++)
            map_active[i] = here.active[i];
        map_z = t->z;
        for (int r = 0; r < cells; r++)
            for (int c = 0; c < cells; c++) {
                const float u = -half + (c + 0.5f) * 2 * half / cells; // across
                const float w = half - (r + 0.5f) * 2 * half / cells;  // up
                vec3 p = {-w, u, t->z};
                map[r][c] = (uint8_t)(climb_reach(robot_rig, p).robot + 1);
            }
    }

    // room around the map for the robots' names: a line above and below, a
    // name's width at the sides
    const float size = 300.0f, ey = ImGui::GetTextLineHeight() + 4.0f,
                ex = ImGui::CalcTextSize("Bumblebee").x + 6.0f;
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 o = ImGui::GetCursorScreenPos();
    ImVec2 a = ImVec2(o.x + ex, o.y + ey);
    ImVec2 b = ImVec2(a.x + size, a.y + size);
    const float cell = size / cells;
    for (int r = 0; r < cells; r++)
        for (int c = 0; c < cells; c++) {
            ImU32 col = map[r][c] ? colours[map[r][c] - 1] : IM_COL32(45, 45, 45, 255);
            if (map[r][c])
                col = (col & 0x00FFFFFF) | 0x99000000; // dim, so the target shows
            dl->AddRectFilled(ImVec2(a.x + c * cell, a.y + r * cell),
                              ImVec2(a.x + (c + 1) * cell, a.y + (r + 1) * cell),
                              col);
        }
    dl->AddRect(a, b, IM_COL32(200, 200, 200, 255));
    // the world axes, in the top-left corner: +x down, +y right
    {
        const ImU32 ax = IM_COL32(235, 235, 235, 255);
        const float L = 28.0f;
        ImVec2 c0 = ImVec2(a.x + 10, a.y + 10);
        ImVec2 cx = ImVec2(c0.x, c0.y + L), cy = ImVec2(c0.x + L, c0.y);
        dl->AddLine(c0, cx, ax, 2.0f);
        dl->AddTriangleFilled(ImVec2(cx.x - 4, cx.y - 6), ImVec2(cx.x + 4, cx.y - 6),
                              ImVec2(cx.x, cx.y), ax);
        dl->AddText(ImVec2(cx.x + 4, cx.y - 12), ax, "x");
        dl->AddLine(c0, cy, ax, 2.0f);
        dl->AddTriangleFilled(ImVec2(cy.x - 6, cy.y - 4), ImVec2(cy.x - 6, cy.y + 4),
                              ImVec2(cy.x, cy.y), ax);
        dl->AddText(ImVec2(cy.x - 4, cy.y + 3), ax, "y");
    }
    // each robot's name beside the side its base is on, level with the base
    for (int i = 0; i < 3; i++) {
        vec3 base = climb_robot_base_mm(&robot_rig->robots[i]);
        const float u = base.y, w = -base.x; // on the map: across, up
        ImVec2 ts = ImGui::CalcTextSize(names[i]);
        float bx = a.x + (fminf(fmaxf(u, -half), half) + half) / (2 * half) * size;
        float by = a.y + (half - fminf(fmaxf(w, -half), half)) / (2 * half) * size;
        ImVec2 at;
        if (fabsf(u) > fabsf(w))
            at = ImVec2(u < 0 ? a.x - ts.x - 3 : b.x + 3, by - ts.y * 0.5f);
        else
            at = ImVec2(bx - ts.x * 0.5f, w > 0 ? o.y : b.y + 2);
        dl->AddText(at, colours[i], names[i]);
    }
    ImGui::SetCursorScreenPos(a);
    ImGui::InvisibleButton("##climbmap", ImVec2(size, size));
    if (ImGui::IsItemActive()) {
        ImVec2 m = ImGui::GetIO().MousePos;
        const float u =
            fminf(fmaxf((m.x - a.x) / size * 2 * half - half, -half), half);
        const float w =
            fminf(fmaxf(half - (m.y - a.y) / size * 2 * half, -half), half);
        t->y = roundf(u / 5.0f) * 5.0f;
        t->x = -roundf(w / 5.0f) * 5.0f;
        here = climb_reach(robot_rig, *t);
    }
    // the target
    ImVec2 tp = ImVec2(a.x + (t->y + half) / (2 * half) * size,
                       a.y + (half + t->x) / (2 * half) * size);
    if (here.robot >= 0) {
        dl->AddCircleFilled(tp, 6.0f, colours[here.robot]);
        dl->AddCircle(tp, 6.0f, IM_COL32_WHITE, 0, 2.0f);
    } else {
        // white, not red: red is optimus
        const ImU32 mark = IM_COL32_WHITE;
        dl->AddLine(ImVec2(tp.x - 6, tp.y - 6), ImVec2(tp.x + 6, tp.y + 6), mark, 3);
        dl->AddLine(ImVec2(tp.x - 6, tp.y + 6), ImVec2(tp.x + 6, tp.y - 6), mark, 3);
    }
    ImGui::SetCursorScreenPos(ImVec2(o.x, b.y + ey + 4));

    const bool ok = here.robot >= 0;
    if (!ok) {
        ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f),
                           "No active robot can hold a ball here: move the "
                           "target into a coloured area or lower it.");
        ImGui::BeginDisabled();
    }
    if (ImGui::Button("Present Ball##climb")) {
        curriculum->climb_robot = here.robot;
        curriculum->trial_counter++;
        curriculum->state = TR_CLIMB_PRESENT;
    }
    if (!ok)
        ImGui::EndDisabled();
}

void ramp_obstacle_task_gui(Curriculum *curriculum, RobotRig *robot_rig,
                            ShelterContext &shelter_context,
                            std::shared_ptr<spdlog::logger> my_logger,
                            mj_context *mj_c, JoystickState *joystick_state,
                            TSQueue<NetCmd> *netq) {

    // for (int i = 0; i < 3; i++) {
    //     ImGui::Text("%d", robot_rig->ball_counter[i]);
    //     ImGui::SameLine();
    // }

    ImGui::Separator();
    ImGui::Text("Ball Dispenser");
    // if (ImGui::SliderInt("Max number of balls",
    //                      &robot_rig->max_number_of_dispense_balls, 0, 30)) {
    //     for (int i = 0; i < robot_rig->num_robots; i++) {
    //         robot_rig->decrese_ball_counter[i] =
    //             robot_rig->max_number_of_dispense_balls;
    //     }
    // }
    if (ImGui::BeginTable("Select Dispender", 3,
                          ImGuiTableFlags_Resizable |
                              ImGuiTableFlags_NoSavedSettings |
                              ImGuiTableFlags_Borders)) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("Bumblebee");
        ImGui::TableNextColumn();
        ImGui::Text("Optimus");
        ImGui::TableNextColumn();
        ImGui::Text("Grimlock");
        ImGui::TableNextColumn();

        ImGui::TableNextRow();
        for (int i = 0; i < robot_rig->num_robots; i++) {
            ImGui::TableNextColumn();
            std::string name = "close##" + std::to_string(i);
            if (robot_rig->dispenser_close[i]) {
                selectable_progress_bar(
                    name.c_str(), "close", robot_rig->decrese_ball_counter[i],
                    float(robot_rig->max_number_of_dispense_balls),
                    ImVec2(200, 20));
            } else {
                if (ImGui::Button(name.c_str())) {
                    robot_rig->decrese_ball_counter[i] =
                        robot_rig->max_number_of_dispense_balls;
                    robot_rig->dispenser_close[i] = true;
                }
            }
            ImGui::SameLine();
            name = "far##" + std::to_string(i);
            if (!robot_rig->dispenser_close[i]) {
                selectable_progress_bar(
                    name.c_str(), "far", robot_rig->decrese_ball_counter[i],
                    float(robot_rig->max_number_of_dispense_balls),
                    ImVec2(200, 20));
            } else {
                if (ImGui::Button(name.c_str())) {
                    robot_rig->decrese_ball_counter[i] =
                        robot_rig->max_number_of_dispense_balls;
                    robot_rig->dispenser_close[i] = false;
                }
            }
        }

        ImGui::EndTable();
    }
    ImGui::Spacing();

    const char *curr_mode_names[] = {"SingleBallTrain", "RampBallTrain",
                                     "Automatic", "ContainerTask",
                                     "ClimbTask"};
    int currentItem = static_cast<int>(curriculum->curr_mode);
    bool disable_listbox;
    if (curriculum->state == TR_WAIT_RAT_FETCH ||
        curriculum->state == TR_IDLE ||
        (curriculum->curr_mode == ClimbTask &&
         curriculum->state == TR_SELECT_TRIAL)) {
        disable_listbox = false;
    } else {
        disable_listbox = true;
    }
    if (disable_listbox) {
        ImGui::BeginDisabled();
    }
    if (ImGui::ListBox("Mode", &currentItem, curr_mode_names,
                       IM_ARRAYSIZE(curr_mode_names), 5)) {
        curriculum->curr_mode = static_cast<CurrMode>(currentItem);
    }
    if (disable_listbox) {
        ImGui::EndDisabled();
    }
    ImGui::Checkbox("Play Sound", &curriculum->play_sound);
    ImGui::SameLine();
    ImGui::Checkbox("Auto Door Open", &curriculum->auto_door_open);

    std::string msg_succ = "Success: " + std::to_string(curriculum->success);
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "%s", msg_succ.c_str());
    ImGui::SameLine();
    std::string msg_fail = " Fail: " + std::to_string(curriculum->fail);
    ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "%s", msg_fail.c_str());
    ImGui::SameLine();
    std::string msg_total =
        " Total: " + std::to_string(curriculum->trial_counter);
    ImGui::Text("%s", msg_total.c_str());

    std::string reward_omitted_string =
        "Reward Omitted: " + std::to_string(curriculum->reward_omit);
    ImGui::TextColored(ImVec4(0.6f, 0.2f, 0.8f, 1.0f), "%s",
                       reward_omitted_string.c_str());
    ImGui::SameLine();
    std::string miss_in_a_row_string =
        "Miss in a Row: " + std::to_string(curriculum->miss_in_a_row);
    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "%s",
                       miss_in_a_row_string.c_str());
    ImGui::SameLine();

    std::ostringstream oss_reward;
    oss_reward << "Total Reward: " << std::fixed << std::setprecision(2)
               << curriculum->acc_reward << " ml";
    ImGui::TextColored(ImVec4(1.0f, 1.0f, 1.0f, 1.0f), "%s",
                       oss_reward.str().c_str());

    // ClimbTask needs no curriculum: one button starts the session, which goes
    // straight to choosing where the ball goes.
    if (curriculum->curr_mode == ClimbTask &&
        curriculum->session_state != SessionRunning) {
        if (ImGui::Button("Start Climb Task")) {
            curriculum->trial_counter = 0;
            curriculum->success = 0;
            curriculum->fail = 0;
            curriculum->which_trial = -1;
            curriculum->acc_reward = 0;
            curriculum->miss_in_a_row = 0;
            curriculum->reward_omit = 0;
            curriculum->session_state = SessionRunning;
            curriculum->thread =
                new std::thread(&ramp_obstacle_task_state_machine, curriculum,
                                robot_rig, &shelter_context, my_logger, netq);
        }
        return;
    }

    switch (curriculum->session_state) {
    case SessionIdle: {
        ImVec4 yellow_color = ImVec4(0.85f, 0.85f, 0.1f, 1.0f); // Normal
        ImVec4 yellow_hovered = ImVec4(1.0f, 1.0f, 0.4f, 1.0f); // Hovered
        ImVec4 yellow_active =
            ImVec4(1.0f, 0.9f, 0.2f, 1.0f); // Active (clicked)

        ImGui::PushStyleColor(ImGuiCol_Button, yellow_color);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, yellow_hovered);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, yellow_active);
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.1f, 0.1f, 0.1f, 1.0f));
        if (ImGui::Button("Loaded today's curriculum?")) {
            curriculum->session_state = CurriculumLoaded;
        }
        ImGui::PopStyleColor(4); // Revert to default styles

        break;
    }
    case CurriculumLoaded: {
        if (ImGui::Button("Start New Session")) {
            curriculum->trial_counter = 0;
            curriculum->success = 0;
            curriculum->fail = 0;
            curriculum->which_trial = -1;
            curriculum->start_from = 0;
            curriculum->acc_reward = 0;
            curriculum->session_state = SessionRunning;
            curriculum->miss_in_a_row = 0;
            curriculum->reward_omit = 0;
            curriculum->thread =
                new std::thread(&ramp_obstacle_task_state_machine, curriculum,
                                robot_rig, &shelter_context, my_logger, netq);
        }
        break;
    }
    case SessionRunning: {
        if (curriculum->state == TR_IDLE && curriculum->curr_mode == ClimbTask) {
            // The state machine starts in TR_IDLE; if it sets that after this,
            // the next frame moves on again.
            curriculum->state = TR_SELECT_TRIAL;
        } else if (curriculum->state == TR_IDLE) {
            if (ImGui::Button("Start")) {
                curriculum->state = TR_WAIT_RAT_FETCH;
            }

            if (ImGui::SliderInt("From", &curriculum->start_from, 0,
                                 curriculum->exp_curr.size() - 1)) {
                curriculum->which_trial = curriculum->start_from - 1;
            }
        }

        if (curriculum->state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door") ||
                is_valid_y_press(joystick_state, curriculum,
                                 last_y_press_time)) {
                curriculum->state = TR_OPEN_DOOR;
                shelter_context.entry_open = true;
            }
        }

        if (curriculum->curr_mode == SingleBallTrain) {
            if (curriculum->state == TR_WAIT_BALL_TRIGGER) {
                if (ImGui::Button("Open Gripper") ||
                    is_valid_y_press(joystick_state, curriculum,
                                     last_y_press_time)) {
                    curriculum->state = TR_OPEN_GRIPPER;
                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }
            }

            if (curriculum->state == TR_WAIT_ROBOT_MOVE_AWAY) {
                if (ImGui::Button("Move Away Robot") ||
                    is_valid_y_press(joystick_state, curriculum,
                                     last_y_press_time)) {
                    curriculum->state = TR_BALL_DROP;
                    joystick_state->evt_queued = false;
                    joystick_state->btn_id = JS_BTN_NULL;
                }
            }
        }

        if (curriculum->state == TR_WAIT_BALL_TRIGGER &&
            curriculum->curr_mode != SingleBallTrain) {
            if (ImGui::Button("Drop Ball")) {
                curriculum->state = TR_BALL_DROP;
            }
        }

        if (curriculum->state == TR_SIMULATE_BALL) {
            for (int i = 0; i < 3; i++) {
                if (curriculum->exp_curr[curriculum->which_trial]
                        .balls[i]
                        .state == ONRAMP) {
                    mj_ball_update(
                        &robot_rig->balls[i],
                        &curriculum->exp_curr[curriculum->which_trial].ramps[i],
                        &curriculum->exp_curr[curriculum->which_trial]
                             .containers[i],
                        &curriculum->exp_curr[curriculum->which_trial]
                             .long_containers[i],
                        &curriculum->exp_curr[curriculum->which_trial].balls[i],
                        mj_c);
                }
            }
            bool has_reposition = false;
            for (int i = 0; i < 3; i++) {
                if (curriculum->exp_curr[curriculum->which_trial]
                        .containers_after[i]
                        .state == ONARENA) {
                    has_reposition = true;
                    break;
                }
            }
            curriculum->state =
                has_reposition ? TR_REPOSITION_CONTAINERS : TR_WAIT_RAT_FETCH;
        }

        if (curriculum->curr_mode == ClimbTask &&
            curriculum->state == TR_CLIMB_HOLD) {
            const int r = curriculum->climb_robot;
            ImGui::Separator();
            ImGui::Text("%s is holding the ball at X %.0f, Y %.0f, "
                        "height %.0f mm",
                        robot_rig->robots[r].name.c_str(),
                        curriculum->climb_target.x, curriculum->climb_target.y,
                        curriculum->climb_target.z);
            if (ImGui::Button("Open Gripper & Go Home##climb")) {
                curriculum->state = TR_CLIMB_RELEASE;
            }
        }

        if (curriculum->state == TR_WAIT_RAT_FETCH) {
            fetch_reaction_gui(curriculum, shelter_context, true, my_logger,
                               joystick_state, netq);

            // if (ImGui::Button("Skip")) {
            //     curriculum->state = TR_SELECT_TRIAL;
            // }
        }

        if (curriculum->state == TR_SELECT_TRIAL) {

            if (curriculum->curr_mode == ClimbTask) {
                climb_target_gui(curriculum, robot_rig);
            } else if (curriculum->curr_mode == RampBallTrain) {
                static int train_which_trial;
                static float train_ball_height;
                static int train_last_selected_trial = -1;
                static int train_repeat_count = 0;

                ImGui::InputInt("Select Trial", &train_which_trial);
                train_which_trial = clamp(train_which_trial, 0,
                                          curriculum->exp_curr.size() - 1);
                const std::string &trial_name =
                    curriculum->exp_curr[train_which_trial].name;
                ImGui::Text("Selected Trial Name: ");
                ImGui::SameLine();
                ImGui::PushStyleColor(
                    ImGuiCol_Text,
                    ImVec4(0.8f, 0.2f, 0.9f, 1.0f)); // vibrant purple
                ImGui::Text("%s", trial_name.c_str());
                ImGui::PopStyleColor();
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.3f, 1.0f),
                                   "Repeat Count: %d", train_repeat_count);

                int robot_idx_active_balls = 0;
                for (int j = 0; j < 3; j++) {
                    if (curriculum->exp_curr[train_which_trial]
                            .balls[j]
                            .state == ONRAMP) {
                        robot_idx_active_balls = j;
                        break;
                    }
                }
                train_ball_height = curriculum->exp_curr[train_which_trial]
                                        .balls[robot_idx_active_balls]
                                        .xyz.z;

                std::vector<int> items;
                for (int i = 1; i < 26; ++i) {
                    items.push_back(i * 5);
                }

                int bh_int = static_cast<int>(train_ball_height);
                auto it = std::find(items.begin(), items.end(), bh_int);
                int selected_index;
                if (it != items.end()) {
                    selected_index = std::distance(items.begin(), it);
                } else {
                    items.push_back(bh_int);
                    std::sort(items.begin(), items.end());
                    // After sorting, find new index
                    auto new_it = std::find(items.begin(), items.end(), bh_int);
                    selected_index = std::distance(items.begin(), new_it);
                }

                int columns = 10;
                if (ImGui::BeginTable("BallHeightTable", columns)) {
                    for (int i = 0; i < items.size(); ++i) {
                        if (i % columns == 0)
                            ImGui::TableNextRow();

                        ImGui::TableSetColumnIndex(i % columns);
                        std::string selection_str = std::to_string(items[i]);
                        if (ImGui::Selectable(selection_str.c_str(),
                                              selected_index == i)) {
                            selected_index = i;
                            curriculum->exp_curr[train_which_trial]
                                .balls[robot_idx_active_balls]
                                .xyz.z = items[selected_index];
                            train_ball_height = items[selected_index];
                        }
                    }
                    ImGui::EndTable();
                }
                if (ImGui::Button("Run Selection")) {
                    curriculum->trial_counter++;
                    curriculum->which_trial = train_which_trial;
                    curriculum->state = TR_START_NEW;
                    if (train_which_trial == train_last_selected_trial) {
                        train_repeat_count++;
                    } else {
                        train_repeat_count = 0;
                        train_last_selected_trial = train_which_trial;
                    }
                }
            } else if (curriculum->curr_mode == ContainerTask) {
                if (curriculum->trial_counter != 0) {
                    if (ImGui::Button("Clean and Repeat")) {
                        curriculum->state = TR_CLEAN;
                        // repeat the same trial
                    }

                    if (ImGui::Button("Repeat")) {
                        curriculum->trial_counter++;
                        curriculum->state = TR_START_NEW;
                    }
                }
                if (ImGui::Button("Next")) {
                    // move on to next trial
                    curriculum->trial_counter++;
                    curriculum->which_trial++;
                    if (curriculum->which_trial ==
                        curriculum->exp_curr.size()) {
                        curriculum->which_trial = 0;
                    }
                    curriculum->state = TR_START_NEW;
                }
            } else {
                curriculum->trial_counter++;
                curriculum->which_trial++;
                if (curriculum->which_trial == curriculum->exp_curr.size()) {
                    curriculum->which_trial = 0;
                }
                curriculum->state = TR_START_NEW;
            }
        }
    }
    }
}

#endif
