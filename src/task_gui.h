#ifndef TASKGUI
#define TASKGUI

#include "imgui.h"
#include <thread>
#include "task_state_machine.h"

// state machines for different task
enum TaskType {
    ramp_obstacle_task = 0,
    ball_drop_task = 1,
    ramp_only_task = 2
};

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
}



static void ramp_obstacle_task_gui(Curriculum* curriculum, RobotRig *robot_rig, ShelterContext& shelter_context, std::shared_ptr<spdlog::logger> my_logger) 
{
    for (int i=0; i<3; i++) {
        ImGui::Text("%d", robot_rig->balls[i].counter); ImGui::SameLine();
    }

    if(ImGui::Button("Reload")) 
    {
        for (int i=0; i<3; i++) {
            robot_rig->balls[i].counter = 0;
        }
    }


    if (!curriculum->activate) {
        ImGui::Checkbox("Random", &curriculum->random_permutation); // Edit bools storing our window open/close state
        ImGui::SameLine();
    }
    
    if (ImGui::Button(curriculum->activate ? "End Session" : "Start New Session"))
    {
        if (!curriculum->activate)
        {
            curriculum->thread = new std::thread(&ramp_obstacle_task_state_machine, curriculum, robot_rig, &shelter_context, my_logger);
            curriculum->activate = true;
            curriculum->which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            curriculum->state = TR_EXIT;
            curriculum->thread->join();
            curriculum->activate = false;
            curriculum->count = 0;
            curriculum->which_trial = -1;
            curriculum->trial_repeat_counter = 0;
        }
    }

    if (curriculum->activate)
    {

        ImGui::Text("Balls fetched: %d", curriculum->count); 
        ImGui::SameLine();
        ImGui::Text("Repeats: %d", curriculum->trial_repeat_counter);

        if (curriculum->state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                curriculum->state = TR_WAIT_RAT_FETCH;
            }
        }

        if (curriculum->state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                curriculum->state = TR_OPEN_DOOR;
                shelter_context.entry_open = true;
            }
        }

        if (curriculum->state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                curriculum->state = TR_BALL_DROP;
            }
        }

        if (curriculum->state == TR_WAIT_RAT_FETCH)
        {
            fetch_reaction_gui(curriculum, shelter_context, true, my_logger);
        }

        if (curriculum->state == TR_SELECT_TRIAL)
        {
            if (curriculum->which_trial != -1) {
                if (ImGui::Button("Previous")) {
                    if (curriculum->which_trial == 0) {
                        curriculum->which_trial = curriculum->exp_curr.size()-1;
                    } else {
                        curriculum->which_trial--;
                    }
                    curriculum->trial_repeat_counter = 0;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();

                if (ImGui::Button("Repeat")) {
                    curriculum->trial_repeat_counter++;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();
            }
            
            if (ImGui::Button("Next")) {
                curriculum->which_trial++;
                if (curriculum->which_trial == curriculum->exp_curr.size()) {
                    if (curriculum->random_permutation) {
                        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
                    }
                    curriculum->which_trial = 0;
                }
                curriculum->trial_repeat_counter = 0;
                curriculum->state = TR_START_NEW; 
            }
        }
    }
}


static void ball_drop_task_gui(Curriculum* curriculum, RobotRig *robot_rig, ShelterContext& shelter_context, std::shared_ptr<spdlog::logger> my_logger) 
{
    for (int i=0; i<3; i++) {
        ImGui::Text("%d", robot_rig->balls[i].counter); ImGui::SameLine();
    }
    
    if(ImGui::Button("Reload")) 
    {
        for (int i=0; i<3; i++) {
            robot_rig->balls[i].counter = 0;
        }
    }

    if (!curriculum->activate) {
        ImGui::Checkbox("Random", &curriculum->random_permutation); // Edit bools storing our window open/close state
        ImGui::SameLine();
    }

    if (ImGui::Button(curriculum->activate ? "End Session" : "Start New Session"))
    {
        if (!curriculum->activate)
        {
            curriculum->thread = new std::thread(&ball_drop_task_state_machine, curriculum, robot_rig, &shelter_context, my_logger);
            curriculum->activate = true;
            curriculum->which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            curriculum->state = TR_EXIT;
            curriculum->thread->join();
            curriculum->activate = false;
            curriculum->count = 0;
            curriculum->which_trial = -1;
            curriculum->trial_repeat_counter = 0;
        }
    }

    if (curriculum->activate)
    {

        ImGui::Text("Ball fetched: %d", curriculum->count);
        ImGui::SameLine();
        ImGui::Text("Repeats: %d", curriculum->trial_repeat_counter);

        if (curriculum->state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                curriculum->state = TR_WAIT_RAT_FETCH;
            }
        }

        if (curriculum->state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                curriculum->state = TR_OPEN_DOOR;
            }

            if (ImGui::Button("Skip"))
            {
                curriculum->state = TR_OPEN_DOOR;
            }
        }

        if (curriculum->state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                curriculum->state = TR_BALL_DROP;
            }
        }

        if (curriculum->state == TR_WAIT_RAT_FETCH)
        {
            fetch_reaction_gui(curriculum, shelter_context, false, my_logger);
            if (ImGui::Button("Skip")) {
                curriculum->state = TR_SELECT_TRIAL;
            }
        }

        if (curriculum->state == TR_SELECT_TRIAL)
        {
            if (curriculum->which_trial != -1) {
                if (ImGui::Button("Previous")) {
                    if (curriculum->which_trial == 0) {
                        curriculum->which_trial = curriculum->exp_curr.size()-1;
                    } else {
                        curriculum->which_trial--;
                    }
                    curriculum->trial_repeat_counter = 0;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();

                if (ImGui::Button("Repeat")) {
                    curriculum->trial_repeat_counter++;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();
            }
            
            if (ImGui::Button("Next")) {
                curriculum->which_trial++;
                if (curriculum->which_trial == curriculum->exp_curr.size()) {
                    if (curriculum->random_permutation) {
                        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
                    }
                    curriculum->which_trial = 0;
                }
                curriculum->trial_repeat_counter = 0;
                curriculum->state = TR_START_NEW; 
            }
        }
    }
}


static void ramp_only_task_gui(Curriculum* curriculum, RobotRig *robot_rig, ShelterContext& shelter_context, std::shared_ptr<spdlog::logger> my_logger) 
{
    for (int i=0; i<3; i++) {
        ImGui::Text("%d", robot_rig->balls[i].counter); ImGui::SameLine();
    }
    
    if(ImGui::Button("Reload")) 
    {
        for (int i=0; i<3; i++) {
            robot_rig->balls[i].counter = 0;
        }
    }

    if (!curriculum->activate) {
        ImGui::Checkbox("Random", &curriculum->random_permutation); // Edit bools storing our window open/close state
        ImGui::SameLine();
    }

    if (ImGui::Button(curriculum->activate ? "End Session" : "Start New Session"))
    {
        if (!curriculum->activate)
        {
            curriculum->thread = new std::thread(&ramp_only_task_state_machine, curriculum, robot_rig, &shelter_context, my_logger);
            curriculum->activate = true;
            curriculum->which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            curriculum->state = TR_EXIT;
            curriculum->thread->join();
            curriculum->activate = false;
            curriculum->count = 0;
            curriculum->trial_repeat_counter = 0;
            curriculum->which_trial = -1;
        }
    }

    if (curriculum->activate)
    {

        ImGui::Text("Ball fetched: %d", curriculum->count);
        ImGui::SameLine();
        ImGui::Text("Repeats: %d", curriculum->trial_repeat_counter);

        if (curriculum->state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                curriculum->state = TR_WAIT_RAT_FETCH;
            }
        }

        if (curriculum->state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                curriculum->state = TR_OPEN_DOOR;
                shelter_context.entry_open = true;
            }
        }

        if (curriculum->state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                curriculum->state = TR_BALL_DROP;
            }
        }

        if (curriculum->state == TR_WAIT_RAT_FETCH)
        {
            fetch_reaction_gui(curriculum, shelter_context, true, my_logger);
        }

        if (curriculum->state == TR_SELECT_TRIAL)
        {
            if (curriculum->which_trial != -1) {
                if (ImGui::Button("Previous")) {
                    if (curriculum->which_trial == 0) {
                        curriculum->which_trial = curriculum->exp_curr.size()-1;
                    } else {
                        curriculum->which_trial--;
                    }
                    curriculum->trial_repeat_counter = 0;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();

                if (ImGui::Button("Repeat")) {
                    curriculum->trial_repeat_counter++;
                    curriculum->state = TR_START_NEW; 
                }
                ImGui::SameLine();
            }
            
            if (ImGui::Button("Next")) {
                curriculum->which_trial++;
                if (curriculum->which_trial == curriculum->exp_curr.size()) {
                    if (curriculum->random_permutation) {
                        generate_random_permutation(curriculum->trial_order, curriculum->exp_curr.size());
                    }
                    curriculum->which_trial = 0;
                }
                curriculum->trial_repeat_counter = 0;
                curriculum->state = TR_START_NEW; 
            }
        }
    }
}


#endif


