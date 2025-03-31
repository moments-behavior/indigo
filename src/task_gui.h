#ifndef TASKGUI
#define TASKGUI

#include "imgui.h"
#include <thread>
#include "task_state_machine.h"


static void fetch_reaction_gui(Curriculum* curriculum, ShelterContext& shelter_context, bool give_ball, std::shared_ptr<spdlog::logger> my_logger)
{
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
    ImGui::Dummy(ImVec2(0.0f, 20.0f));
    if (ImGui::Button("Reward/CloseDoor/BallDoorToggle"))
    {
        my_logger->info("Reward/CloseDoor/BallDoorToggle");
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet

        if (!shelter_context.offline)
        {
            if (curriculum->play_sound) 
            {
                {
                    ENetPacket *packet = enet_packet_create("sound",
                                                            strlen("sound") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create("reward",
                                                        strlen("reward") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open)
            {
                ENetPacket *packet = enet_packet_create("Close Door",
                                                        strlen("Close Door") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }
        }

        if (curriculum->which_trial != -1)
        {
            curriculum->count++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }

    ImGui::PopStyleColor(1);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5, 0, 1.0f));

    if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle"))
    {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        // add reward omit
        my_logger->info("RewardLittle/CloseDoor/BallDoorToggle");
        if (!shelter_context.offline)
        {
            {
                ENetPacket *packet = enet_packet_create("reward_lit",
                                                        strlen("reward_lit") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open)
            {
                ENetPacket *packet = enet_packet_create("Close Door",
                                                        strlen("Close Door") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }
        }

        if (curriculum->which_trial != -1)
        {
            curriculum->count++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(1);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.3, 0, 1.0f));

    if (ImGui::Button("CloseDoor/BallDoorToggle"))
    {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor/BallDoorToggle");
        if (!shelter_context.offline)
        {
            if (shelter_context.entry_open)
            {
                ENetPacket *packet = enet_packet_create("Close Door",
                                                        strlen("Close Door") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }
        }

        if (curriculum->which_trial != -1)
        {
            curriculum->count++;
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(1);

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2, 0, 1.0f));
    if (ImGui::Button("CloseDoor"))
    {
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet
        my_logger->info("CloseDoor");
        if (!shelter_context.offline)
        {
            if (shelter_context.entry_open)
            {
                ENetPacket *packet = enet_packet_create("Close Door",
                                                        strlen("Close Door") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }
        }
        curriculum->state = TR_SELECT_TRIAL;
    }
    ImGui::PopStyleColor(1);

    if (give_ball) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
        if (ImGui::Button("GiveBall"))
        {
            my_logger->info("GiveBall");
            curriculum->state = TR_GIVE_BALL;
        }
        ImGui::PopStyleColor(1);
    }

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0f, 0.7f, 1.0f));
    if (ImGui::Button("Reward/CloseDoor/BallDoorToggle/EndSession"))
    {
        my_logger->info("Reward/CloseDoor/BallDoorToggle/EndSession");
        // condition for start new trial is to close the door
        // TODO: make sure get the state from the door using enet

        if (!shelter_context.offline)
        {
            if (curriculum->play_sound) 
            {
                {
                    ENetPacket *packet = enet_packet_create("sound",
                                                            strlen("sound") + 1,
                                                            ENET_PACKET_FLAG_RELIABLE);
                    enet_peer_send(shelter_context.peer, 0, packet);
                }
            }

            {
                ENetPacket *packet = enet_packet_create("reward",
                                                        strlen("reward") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }

            if (shelter_context.entry_open)
            {
                ENetPacket *packet = enet_packet_create("Close Door",
                                                        strlen("Close Door") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
                shelter_context.entry_open = false;
            }

            {
                ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                        strlen("Ball Door Toggle") + 1,
                                                        ENET_PACKET_FLAG_RELIABLE);
                enet_peer_send(shelter_context.peer, 0, packet);
            }
        }

        if (curriculum->which_trial != -1)
        {
            curriculum->count++;
        }
                   
        curriculum->state = TR_EXIT;
        curriculum->thread->join();
        curriculum->session_state = SessionIdle;
        curriculum->which_trial = -1;
        curriculum->start_from = 0;
    }
    ImGui::PopStyleColor(1); 

}



static void ramp_obstacle_task_gui(Curriculum* curriculum, RobotRig *robot_rig, ShelterContext& shelter_context, std::shared_ptr<spdlog::logger> my_logger, mj_context* mj_c) 
{
    for (int i=0; i<3; i++) {
        ImGui::Text("%d", robot_rig->ball_counter[i]); ImGui::SameLine();
    }

    if(ImGui::Button("Reload")) 
    {
        for (int i=0; i<3; i++) {
            robot_rig->ball_counter[i] = 0;
        }
    }

    const char* curr_mode_names[] = {"SingleBallTrain","RampBallTrain","Automatic"};
    int currentItem = static_cast<int>(curriculum->curr_mode);
    if (ImGui::ListBox("Mode", &currentItem, curr_mode_names, IM_ARRAYSIZE(curr_mode_names), 3)) {
        curriculum->curr_mode = static_cast<CurrMode>(currentItem);
    }
    
    ImGui::Checkbox("Play sound", &curriculum->play_sound);
    ImGui::Text("Summary: balls fetched: %d, ", curriculum->count);
    ImGui::SameLine();
    ImGui::Text("trials ran: %d", curriculum->trail_counter);

    switch (curriculum->session_state) {
        case SessionIdle:
        {
            ImVec4 yellow_color = ImVec4(0.85f, 0.85f, 0.1f, 1.0f);         // Normal
            ImVec4 yellow_hovered = ImVec4(1.0f, 1.0f, 0.4f, 1.0f);       // Hovered
            ImVec4 yellow_active  = ImVec4(1.0f, 0.9f, 0.2f, 1.0f);       // Active (clicked)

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
        case CurriculumLoaded:
        {
            if (ImGui::Button("Start New Session")) {
                curriculum->trail_counter = 0;
                curriculum->count = 0;
                curriculum->which_trial = -1;
                curriculum->start_from = 0;
                curriculum->session_state = SessionRunning;
                curriculum->thread = new std::thread(&ramp_obstacle_task_state_machine, curriculum, robot_rig, &shelter_context, my_logger);
            }        
            break;
        }
        case SessionRunning:
        {
            if (curriculum->state == TR_IDLE)
            {
                if (ImGui::Button("Start"))
                {
                    curriculum->state = TR_WAIT_RAT_FETCH;
                }

                if (ImGui::SliderInt("From",&curriculum->start_from,0,curriculum->exp_curr.size()-1)) {
                    curriculum->which_trial = curriculum->start_from-1;
                }
            }

            if (curriculum->state == TR_WAIT_OPEN_DOOR) {
                if (ImGui::Button("Open Door"))
                {
                    curriculum->state = TR_OPEN_DOOR;
                    shelter_context.entry_open = true;
                }
            }

            if (curriculum->curr_mode == SingleBallTrain) {
                if (curriculum->state == TR_WAIT_BALL_TRIGGER) 
                {
                    if (ImGui::Button("Open Gripper"))
                    {
                        curriculum->state = TR_OPEN_GRIPPER;
                    }
                }

                if (curriculum->state == TR_WAIT_Robot_Move_Away) {
                    if (ImGui::Button("Move Away Robot"))
                    {
                        curriculum->state = TR_BALL_DROP;
                    }
                }
            }

            if (curriculum->state == TR_WAIT_BALL_TRIGGER && curriculum->curr_mode != SingleBallTrain)
            {
                if (ImGui::Button("Drop Ball"))
                {
                    curriculum->state = TR_BALL_DROP;
                }
            }

            if (curriculum->state == TR_SIMULATE_BALL)
            {
                for (int i = 0; i < 3; i++) {
                    if (curriculum->exp_curr[curriculum->which_trial].balls[i].state == ONRAMP) {
                        mj_ball_update(&robot_rig->balls[i], 
                                    &curriculum->exp_curr[curriculum->which_trial].ramps[i], 
                                    &curriculum->exp_curr[curriculum->which_trial].balls[i], 
                                    mj_c);
                    }
                }
                curriculum->state = TR_WAIT_RAT_FETCH;
            }

            if (curriculum->state == TR_WAIT_RAT_FETCH)
            {
                fetch_reaction_gui(curriculum, shelter_context, true, my_logger);
                
                // if (ImGui::Button("Skip")) {
                //     curriculum->state = TR_SELECT_TRIAL;
                // }
            }

            if (curriculum->state == TR_SELECT_TRIAL)
            {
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
                            if (ImGui::Selectable(selection_str.c_str(), selectedIndex == i)) {
                                selectedIndex = i;
                            }
                        }
                        ImGui::EndTable();
                    }

                    if (curriculum->trail_counter!=0) {
                        if (ImGui::Button("Repeat")) {
                            int which_trial = curriculum->which_trial;
                            int robot_idx_active_balls = 0;
                            for (int j=0; j<3; j++) {
                                if (curriculum->exp_curr[which_trial].balls[j].state == ONRAMP) {
                                    robot_idx_active_balls = j;
                                    break;
                                }  
                            }
                            curriculum->exp_curr[which_trial].balls[robot_idx_active_balls].xyz.z = items[selectedIndex];
                            curriculum->trail_counter++;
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
                    
                        for (int j=0; j<3; j++) {
                            if (curriculum->exp_curr[which_trial].balls[j].state == ONRAMP) {
                                robot_idx_active_balls = j;
                                break;
                            }  
                        }
                        curriculum->exp_curr[which_trial].balls[robot_idx_active_balls].xyz.z = items[selectedIndex];
                        curriculum->trail_counter++;
                        curriculum->which_trial = which_trial;
                        curriculum->state = TR_START_NEW; 
                    }
                } else {
                    curriculum->trail_counter++;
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


