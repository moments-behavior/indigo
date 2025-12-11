#include "ctrl_generated.h"
#include "global.h"
#include "imgui.h"
#include "network.h"
#include "robot_base.h"
#include "robot_control.h"
#include "utility.h"

void create_enet_thread(EnetContext *client, ENetPeer *&orange_connection,
                        ShelterContext *shelter_context, CamCmd *g_last_command,
                        RobotRig *robot_rig, Curriculum *curriculum,
                        bool *quit_enet) {
    flatbuffers::FlatBufferBuilder builder(256);
    f32 last_time = tick();
    f32 current_time = tick();

    while (!(*quit_enet)) {
        // networking
        current_time = tick();
        // Handle All Incoming Packets and Send any enqued packets, does this
        // need to be on another thread?
        service_network(
            client, current_time - last_time, [&](const ENetEvent &evnt) {
                switch (evnt.type) {
                // New connection request or an existing peer accepted our
                // connection request
                case ENET_EVENT_TYPE_CONNECT: {
                    if (evnt.peer == orange_connection) {
                        printf("Network: Successfully connected to Orange! \n");
                        send_bringup_message(builder, orange_connection);
                    }
                    if (evnt.peer == shelter_context->peer) {
                        printf("Network: Successfully connected to "
                               "SimpleShelter! \n");
                    }
                } break;

                // Server has sent us a new packet
                case ENET_EVENT_TYPE_RECEIVE: {
                    // std::cout << " A packet was received" << std::endl;

                    std::vector<uint8_t> data_bytes;
                    data_bytes.assign(evnt.packet->data,
                                      evnt.packet->data +
                                          evnt.packet->dataLength);

                    const camnet::v1::Server *cmd = nullptr;
                    if (!parse_server(data_bytes, cmd))
                        break;
                    if (!cmd || cmd->kind() != camnet::v1::Kind_KindCommand)
                        break;
                    auto ctrl = cmd->control();

                    g_last_command->ctrl = ctrl;
                    g_last_command->job_id = cmd->job_id()->str();
                    g_last_command->epoch = cmd->epoch();
                    g_last_command->seq = cmd->seq();

                    switch (ctrl) {
                    case camnet::v1::ServerControl_OPENCAMERA:
                    case camnet::v1::ServerControl_STARTRECORDING:
                    case camnet::v1::ServerControl_STARTSTREAMING:
                    case camnet::v1::ServerControl_STOPRECORDING:
                    case camnet::v1::ServerControl_STARTTHREAD:
                    case camnet::v1::ServerControl_TAKEPICTURE:
                        send_phase_reply(builder, orange_connection, cmd);
                        break;

                    case camnet::v1::ServerControl_BUMBLEBEEBOARD: {
                        if (robot_rig->robots[0].queue != nullptr) {
                            ThreadMessage action;
                            action = {CameraCalibration, NULL};
                            robot_rig->robots[0].queue->push(action);
                        }
                        break;
                    }

                    case camnet::v1::ServerControl_NEXTPOSE: {
                        std::cout << "next pose" << std::endl;
                        calib_state = CalibNextPose;
                        break;
                    }

                    case camnet::v1::ServerControl_GRIMLOCKBOARD: {
                        if (robot_rig->robots[2].queue != nullptr) {
                            ThreadMessage action;
                            action = {CameraCalibration, NULL};
                            robot_rig->robots[2].queue->push(action);
                        }
                        break;
                    }

                    case camnet::v1::ServerControl_BUMBLEBEEBALL: {
                        if (robot_rig->robots[0].queue != nullptr) {
                            ThreadMessage action;
                            action = {GrabBallCalib, &robot_rig->balls[0]};
                            robot_rig->robots[0].queue->push(action);
                        }
                        break;
                    }

                    case camnet::v1::ServerControl_GRIMLOCKBALL: {
                        if (robot_rig->robots[2].queue != nullptr) {
                            ThreadMessage action;
                            action = {GrabBallCalib, &robot_rig->balls[2]};
                            robot_rig->robots[2].queue->push(action);
                        }
                        break;
                    }

                    case camnet::v1::ServerControl_OPTIMUSBALL: {
                        if (robot_rig->robots[1].queue != nullptr) {
                            ThreadMessage action;
                            action = {GrabBallCalib, &robot_rig->balls[1]};
                            robot_rig->robots[1].queue->push(action);
                        }
                        break;
                    }

                    case camnet::v1::ServerControl_TRIALTRIGGER: {
                        // std::cout << "trigger ball drop" << std::endl;
                        // get the system clock
                        // struct timespec ts_rt1;
                        // clock_gettime(CLOCK_REALTIME, &ts_rt1);
                        // uint64_t real_time =
                        //     (ts_rt1.tv_sec * 1000000000LL) + ts_rt1.tv_nsec;
                        // std::cout << "trial_trigger: " << real_time
                        //           << std::endl;
                        if (curriculum->session_state == SessionRunning &&
                            curriculum->state == TR_WAIT_BALL_TRIGGER) {
                            if (curriculum->curr_mode == SingleBallTrain) {
                                curriculum->state = TR_OPEN_GRIPPER;
                            } else {
                                curriculum->state = TR_BALL_DROP;
                            }
                        }
                        break;
                    }

                    default:
                        break;
                    }

                    // uint8_t *buffer_pointer = evnt.packet->data;
                    // auto server_control =
                    // FetchGame::GetServer(buffer_pointer); if
                    // (server_control->signal_type() ==
                    //     FetchGame::SignalType_INDIGO_TRIAL_TRIGGER) {
                    //     std::cout << "trigger ball drop" << std::endl;
                    //     if (curriculum->session_state == SessionRunning) {
                    //         if (curriculum->state == TR_WAIT_BALL_TRIGGER) {
                    //             curriculum->state = TR_BALL_DROP;
                    //         }
                    //     }
                    // } else if (server_control->signal_type() ==
                    //            FetchGame::SignalType_CalibrationNextPose) {
                    //     std::cout << "calib next pose" << std::endl;
                    //     calib_state = CalibNextPose;
                    // }
                    //
                    //
                    //
                    // auto enet_scene = FetchGame::GetScene(buffer_pointer);
                    // auto enet_ramp = enet_scene->ramp();
                    // ramp_object.pos.x  = enet_ramp->position()->x();
                    // ramp_object.pos.y  = enet_ramp->position()->y();
                    // ramp_object.pos.z  = enet_ramp->position()->z();
                    // ramp_object.orien = enet_ramp->orientation();
                    // f32 ramp_angle_degree = degrees(ramp_object.orien);
                    // std::cout << "Ramp: " << ramp_object.pos.x << ", "  <<
                    // ramp_object.pos.y << ", " << ramp_object.pos.z << "," <<
                    // "at angle (degrees):" << ramp_angle_degree << std::endl;
                    enet_packet_destroy(evnt.packet);
                } break;

                // Server has disconnected
                case ENET_EVENT_TYPE_DISCONNECT: {
                    if (evnt.peer == orange_connection) {
                        printf("Network: Orange has disconnected!\n");
                    } else if (evnt.peer == shelter_context->peer) {
                        printf("Network: SimpleShelter has "
                               "disconnected!\n");
                    }
                } break;
                }
            });
        usleep(10);
    }
}
