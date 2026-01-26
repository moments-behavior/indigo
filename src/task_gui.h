#ifndef TASKGUI
#define TASKGUI

#include "imgui.h"
#include "imgui_internal.h"
#include "js_helper.h"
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
                               JoystickState *joystick_state) {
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
                {
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "dispense;r1;100\n", strlen("dispense;r1;100\n") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open) {
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                {
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "dispense;r1;200\n", strlen("dispense;r1;200\n") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open) {
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                {
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "dispense;r1;300\n", strlen("dispense;r1;300\n") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open) {
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                {
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "dispense;r1;100\n", strlen("dispense;r1;100\n") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open) {
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                {
                    ENetPacket *packet =
                        enet_packet_create("sound", strlen("sound") + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "dispense;r1;50\n", strlen("dispense;r1;50\n") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open) {
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create(
                    "Ball Door Toggle", strlen("Ball Door Toggle") + 1,
                    ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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
                ENetPacket *packet =
                    enet_packet_create("Close Door", strlen("Close Door") + 1,
                                       ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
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

static void ramp_obstacle_task_gui(Curriculum *curriculum, RobotRig *robot_rig,
                                   ShelterContext &shelter_context,
                                   std::shared_ptr<spdlog::logger> my_logger,
                                   mj_context *mj_c,
                                   JoystickState *joystick_state) {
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
                                     "Automatic", "ContainerTask"};
    int currentItem = static_cast<int>(curriculum->curr_mode);
    bool disable_listbox;
    if (curriculum->state == TR_WAIT_RAT_FETCH ||
        curriculum->state == TR_IDLE) {
        disable_listbox = false;
    } else {
        disable_listbox = true;
    }
    if (disable_listbox) {
        ImGui::BeginDisabled();
    }
    if (ImGui::ListBox("Mode", &currentItem, curr_mode_names,
                       IM_ARRAYSIZE(curr_mode_names), 4)) {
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
                                robot_rig, &shelter_context, my_logger);
        }
        break;
    }
    case SessionRunning: {
        if (curriculum->state == TR_IDLE) {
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
            curriculum->state = TR_WAIT_RAT_FETCH;
        }

        if (curriculum->state == TR_WAIT_RAT_FETCH) {
            fetch_reaction_gui(curriculum, shelter_context, true, my_logger,
                               joystick_state);

            // if (ImGui::Button("Skip")) {
            //     curriculum->state = TR_SELECT_TRIAL;
            // }
        }

        if (curriculum->state == TR_SELECT_TRIAL) {

            if (curriculum->curr_mode == RampBallTrain) {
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
