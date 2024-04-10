#ifndef TASKGUI
#define TASKGUI

#include "imgui.h"
#include <thread>
#include "task_state_machine.h"

// state machines for different task
enum TaskType {
    ramp_obstacle_task = 0,
    single_ball_drop_task = 1,
    single_ramp_task = 2
};

static void ramp_obstacle_task_gui(TrialData& trial_data, std::vector<Trial>& exp_curr, RobotRig *robot_rig, ShelterContext& shelter_context) 
{
    if (ImGui::Button(trial_data.activate ? "End Session" : "Start New Session"))
    {
        if (!trial_data.activate)
        {
            trial_data.thread = new std::thread(&ramp_obstacle_task_state_machine, &trial_data, std::ref(exp_curr), robot_rig, &shelter_context);
            trial_data.activate = true;
            trial_data.which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            trial_data.state = TR_EXIT;
            trial_data.thread->join();
            trial_data.activate = false;
            trial_data.count = 0;
            trial_data.which_trial = -1;
            trial_data.state = TR_IDLE;
        }
    }

    if (trial_data.activate)
    {

        ImGui::Text("Number of balls fetched: %d.", trial_data.count);

        if (trial_data.state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                trial_data.state = TR_WAIT_RAT_FETCH;
            }
        }

        if (trial_data.state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                trial_data.state = TR_OPEN_DOOR;
            }
        }

        if (trial_data.state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                trial_data.state = TR_BALL_DROP;
            }
        }

        if (trial_data.state == TR_WAIT_RAT_FETCH)
        {

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
            if (ImGui::Button("Reward/CloseDoor/BallDoorToggle"))
            {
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }

            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5, 0, 1.0f));

            if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                // add reward omit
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.3, 0, 1.0f));

            if (ImGui::Button("CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2, 0, 1.0f));
            if (ImGui::Button("CloseDoor"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
            if (ImGui::Button("Give Ball"))
            {
                trial_data.state = TR_GIVE_BALL;
            }
            ImGui::PopStyleColor(1);
        }


        if (trial_data.state == TR_SELECT_TRIAL)
        {
            if (ImGui::Button("Previous")) {
                trial_data.which_trial--;
                if (trial_data.which_trial == -1) {
                    trial_data.which_trial = exp_curr.size()-1;
                }

                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();


            if (ImGui::Button("Repeat")) {
                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();

            if (ImGui::Button("Next")) {
                trial_data.which_trial++;
                if (trial_data.which_trial == exp_curr.size()) {
                    trial_data.which_trial = 0;
                }
                trial_data.state = TR_START_NEW; 
            }
        }
    }
}

static void single_ball_drop_task_gui(TrialData& trial_data, std::vector<Trial>& exp_curr, RobotRig *robot_rig, ShelterContext& shelter_context) 
{
    if (ImGui::Button(trial_data.activate ? "End Session" : "Start New Session"))
    {
        if (!trial_data.activate)
        {
            trial_data.thread = new std::thread(&single_ball_drop_task_state_machine, &trial_data, std::ref(exp_curr), robot_rig, &shelter_context);
            trial_data.activate = true;
            trial_data.which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            trial_data.state = TR_EXIT;
            trial_data.thread->join();
            trial_data.activate = false;
            trial_data.count = 0;
            trial_data.which_trial = -1;
            trial_data.state = TR_IDLE;
        }
    }

    if (trial_data.activate)
    {

        ImGui::Text("Number of balls fetched: %d.", trial_data.count);

        if (trial_data.state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                trial_data.state = TR_WAIT_RAT_FETCH;
            }
        }

        if (trial_data.state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                trial_data.state = TR_OPEN_DOOR;
            }
        }

        if (trial_data.state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                trial_data.state = TR_BALL_DROP;
            }
        }

        if (trial_data.state == TR_WAIT_RAT_FETCH)
        {

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
            if (ImGui::Button("Reward/CloseDoor/BallDoorToggle"))
            {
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }

            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5, 0, 1.0f));

            if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                // add reward omit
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.3, 0, 1.0f));

            if (ImGui::Button("CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2, 0, 1.0f));
            if (ImGui::Button("CloseDoor"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);
        }

        if (trial_data.state == TR_SELECT_TRIAL)
        {
            if (ImGui::Button("Previous")) {
                trial_data.which_trial--;
                if (trial_data.which_trial == -1) {
                    trial_data.which_trial = exp_curr.size()-1;
                }

                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();


            if (ImGui::Button("Repeat")) {
                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();

            if (ImGui::Button("Next")) {
                trial_data.which_trial++;
                if (trial_data.which_trial == exp_curr.size()) {
                    trial_data.which_trial = 0;
                }
                trial_data.state = TR_START_NEW; 
            }
        }
    }
}


static void single_ramp_task_gui(TrialData& trial_data, std::vector<Trial>& exp_curr, RobotRig *robot_rig, ShelterContext& shelter_context) 
{
    if (ImGui::Button(trial_data.activate ? "End Session" : "Start New Session"))
    {
        if (!trial_data.activate)
        {
            trial_data.thread = new std::thread(&single_ramp_task_state_machine, &trial_data, std::ref(exp_curr), robot_rig, &shelter_context);
            trial_data.activate = true;
            trial_data.which_trial = -1;
        }
        else
        {
            // end session
            // put the ramp away
            trial_data.state = TR_EXIT;
            trial_data.thread->join();
            trial_data.activate = false;
            trial_data.count = 0;
            trial_data.which_trial = -1;
            trial_data.state = TR_IDLE;
        }
    }

    if (trial_data.activate)
    {

        ImGui::Text("Number of balls fetched: %d.", trial_data.count);

        if (trial_data.state == TR_IDLE)
        {
            if (ImGui::Button("Start"))
            {
                trial_data.state = TR_WAIT_RAT_FETCH;
            }
        }

        if (trial_data.state == TR_WAIT_OPEN_DOOR) {
            if (ImGui::Button("Open Door"))
            {
                trial_data.state = TR_OPEN_DOOR;
            }
        }

        if (trial_data.state == TR_WAIT_BALL_TRIGGER)
        {
            if (ImGui::Button("Drop Ball"))
            {
                trial_data.state = TR_BALL_DROP;
            }
        }

        if (trial_data.state == TR_WAIT_RAT_FETCH)
        {

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.5, 0, 1.0f));
            if (ImGui::Button("Reward/CloseDoor/BallDoorToggle"))
            {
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }

            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.5, 0, 1.0f));

            if (ImGui::Button("RewardLittle/CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                // add reward omit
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
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.3, 0, 1.0f));

            if (ImGui::Button("CloseDoor/BallDoorToggle"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }

                    {
                        ENetPacket *packet = enet_packet_create("Ball Door Toggle",
                                                                strlen("Ball Door Toggle") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }

                if (trial_data.which_trial != -1)
                {
                    trial_data.count++;
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2, 0, 1.0f));
            if (ImGui::Button("CloseDoor"))
            {
                // condition for start new trial is to close the door
                // TODO: make sure get the state from the door using enet
                if (!shelter_context.offline)
                {
                    if (shelter_context.entry_open)
                    {
                        ENetPacket *packet = enet_packet_create("Close Door",
                                                                strlen("Close Door") + 1,
                                                                ENET_PACKET_FLAG_RELIABLE);
                        enet_peer_send(shelter_context.peer, 0, packet);
                    }
                }
                trial_data.state = TR_SELECT_TRIAL;
            }
            ImGui::PopStyleColor(1);

            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.0, 0, 1.0f));
            if (ImGui::Button("Give Ball"))
            {
                trial_data.state = TR_GIVE_BALL;
            }
            ImGui::PopStyleColor(1);
        }


        if (trial_data.state == TR_SELECT_TRIAL)
        {
            if (ImGui::Button("Previous")) {
                trial_data.which_trial--;
                if (trial_data.which_trial == -1) {
                    trial_data.which_trial = exp_curr.size()-1;
                }

                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();


            if (ImGui::Button("Repeat")) {
                trial_data.state = TR_START_NEW; 
            }
            ImGui::SameLine();

            if (ImGui::Button("Next")) {
                trial_data.which_trial++;
                if (trial_data.which_trial == exp_curr.size()) {
                    trial_data.which_trial = 0;
                }
                trial_data.state = TR_START_NEW; 
            }
        }
    }
}


#endif


