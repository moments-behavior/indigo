#ifndef TASKGUI
#define TASKGUI

#include "imgui.h"
#include "js_helper.h"
#include "task_state_machine.h"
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
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
    ImGui::Dummy(ImVec2(0.0f, 20.0f));

    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "Success");

    bool valid_Y_press =
        (curriculum->curr_mode == SingleBallTrain &&
         joystick_state->evt_queued && joystick_state->btn_id == JS_BTN_Y);

    if (ImGui::Button("Reward 100ul & all##success") ||
        is_valid_y_press(joystick_state, curriculum, last_y_press_time)) {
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

    ImGui::PopStyleColor(1);

    ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Fail");
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0, 0, 1.0f));
    if (ImGui::Button("Reward 100ul & all##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        // add reward omit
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
    ImGui::PopStyleColor(1);
    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.1, 0, 1.0f));
    if (ImGui::Button("Reward 50ul & all##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        // add reward omit
        my_logger->info("Reward little & all##fail");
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
    ImGui::PopStyleColor(1);
    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.2, 0, 1.0f));
    if (ImGui::Button("CloseDoor/BallDoor##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor/BallDoor##fail");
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
    ImGui::PopStyleColor(1);

    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.3, 0, 1.0f));
    if (ImGui::Button("CloseDoor##fail")) {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor##fail");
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
    ImGui::PopStyleColor(1);

    ImGui::SameLine();
    if (give_ball) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.4, 0, 1.0f));
        if (ImGui::Button("GiveBall##fail")) {
            my_logger->info("GiveBall##fail");
            curriculum->state = TR_GIVE_BALL;
        }
        ImGui::PopStyleColor(1);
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

static void ramp_obstacle_task_gui(Curriculum *curriculum, RobotRig *robot_rig,
                                   ShelterContext &shelter_context,
                                   std::shared_ptr<spdlog::logger> my_logger,
                                   mj_context *mj_c,
                                   JoystickState *joystick_state) {
    // for (int i = 0; i < 3; i++) {
    //     ImGui::Text("%d", robot_rig->ball_counter[i]);
    //     ImGui::SameLine();
    // }

    ImGui::Text("Select Dispenser");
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
            bool is_close = robot_rig->ball_counter[i] < 25;

            ImVec4 base_color =
                ImVec4(0.2f, 0.6f, 0.2f, 1.0f); // dark muted green
            ImVec4 hovered_color = ImVec4(0.25f, 0.7f, 0.25f, 1.0f);
            ImVec4 active_color = ImVec4(0.15f, 0.5f, 0.15f, 1.0f);

            if (is_close) {
                ImGui::PushStyleColor(ImGuiCol_Button, base_color);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, hovered_color);
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, active_color);
            }

            std::string name = "close##" + std::to_string(i);
            if (ImGui::Button(name.c_str())) {
                robot_rig->ball_counter[i] = 0;
            }

            if (is_close) {
                ImGui::PopStyleColor(3);
            }

            ImGui::SameLine();

            if (!is_close) {
                ImGui::PushStyleColor(ImGuiCol_Button, base_color);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, hovered_color);
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, active_color);
            }

            name = "far##" + std::to_string(i);
            if (ImGui::Button(name.c_str())) {
                robot_rig->ball_counter[i] = 25;
            }

            if (!is_close) {
                ImGui::PopStyleColor(3);
            }
        }

        ImGui::EndTable();
    }

    const char *curr_mode_names[] = {"SingleBallTrain", "RampBallTrain",
                                     "Automatic"};
    int currentItem = static_cast<int>(curriculum->curr_mode);
    if (ImGui::ListBox("Mode", &currentItem, curr_mode_names,
                       IM_ARRAYSIZE(curr_mode_names), 3)) {
        curriculum->curr_mode = static_cast<CurrMode>(currentItem);
    }

    ImGui::Checkbox("Play sound", &curriculum->play_sound);

    std::string msg_succ = "Success: " + std::to_string(curriculum->success);
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "%s", msg_succ.c_str());
    ImGui::SameLine();
    std::string msg_fail = " Fail: " + std::to_string(curriculum->fail);
    ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "%s", msg_fail.c_str());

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
            curriculum->session_state = SessionRunning;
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

            if (curriculum->state == TR_WAIT_Robot_Move_Away) {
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
                std::vector<int> items;

                for (int i = 1; i < 25; ++i) {
                    items.push_back(i * 5);
                }

                static int selectedIndex = -1;
                int columns = 10;

                if (ImGui::BeginTable("BallHeightTable", columns)) {
                    for (int i = 0; i < items.size(); ++i) {
                        if (i % columns == 0)
                            ImGui::TableNextRow();

                        ImGui::TableSetColumnIndex(i % columns);
                        std::string selection_str = std::to_string(items[i]);
                        if (ImGui::Selectable(selection_str.c_str(),
                                              selectedIndex == i)) {
                            selectedIndex = i;
                        }
                    }
                    ImGui::EndTable();
                }

                if (curriculum->trial_counter != 0) {
                    if (ImGui::Button("Repeat")) {
                        int which_trial = curriculum->which_trial;
                        int robot_idx_active_balls = 0;
                        for (int j = 0; j < 3; j++) {
                            if (curriculum->exp_curr[which_trial]
                                    .balls[j]
                                    .state == ONRAMP) {
                                robot_idx_active_balls = j;
                                break;
                            }
                        }
                        curriculum->exp_curr[which_trial]
                            .balls[robot_idx_active_balls]
                            .xyz.z = items[selectedIndex];
                        curriculum->trial_counter++;
                        curriculum->state = TR_START_NEW;
                    }
                    ImGui::SameLine();
                }

                if (ImGui::Button("Next")) {
                    int which_trial = curriculum->which_trial + 1;
                    int robot_idx_active_balls = 0;
                    if (which_trial == curriculum->exp_curr.size()) {
                        which_trial = 0;
                    }

                    for (int j = 0; j < 3; j++) {
                        if (curriculum->exp_curr[which_trial].balls[j].state ==
                            ONRAMP) {
                            robot_idx_active_balls = j;
                            break;
                        }
                    }
                    curriculum->exp_curr[which_trial]
                        .balls[robot_idx_active_balls]
                        .xyz.z = items[selectedIndex];
                    curriculum->trial_counter++;
                    curriculum->which_trial = which_trial;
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
