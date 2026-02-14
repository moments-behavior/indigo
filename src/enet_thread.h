#include "ctrl_generated.h"
#include "global.h"
#include "network.h"
#include "robot_base.h"
#include "robot_control.h"
#include "utility.h"
#include <string>
#include <unistd.h>
#include <vector>

struct CamCmdLocal {
    camnet::v1::ServerControl ctrl = camnet::v1::ServerControl_NONE;
    std::string job_id;
    uint32_t epoch = 0;
    uint32_t seq = 0;
};

// Full ENet thread (single owner of host + peers)
void create_enet_thread(ENetHost *host, TSQueue<NetCmd> *net_q, NetStatus *st,
                        RobotRig *robot_rig, Curriculum *curriculum) {
    flatbuffers::FlatBufferBuilder builder(256);

    ENetPeer *orange_peer = nullptr;
    ENetPeer *shelter_peer = nullptr;

    CamCmdLocal last_orange_cmd;
    bool have_last_orange_cmd = false;

    auto connect_ip = [&](ENetPeer *&peer, const char *ip, uint16_t port) {
        if (!host)
            return;
        if (peer)
            return; // already have one (connected or in-progress)

        ENetAddress address{};
        address.port = port;
        // safer than manual packing
        if (enet_address_set_host_ip(&address, ip) != 0) {
            // invalid IP string
            return;
        }

        peer = enet_host_connect(host, &address, 2, 0);
        // peer can be nullptr on failure; that's ok
    };

    auto disconnect_peer = [&](ENetPeer *&peer) {
        if (!peer)
            return;
        // async; peer becomes null when DISCONNECT event arrives
        enet_peer_disconnect(peer, 0);
    };

    auto send_text_reliable = [&](ENetPeer *peer, const std::string &s) {
        if (!peer)
            return;
        if (peer->state != ENET_PEER_STATE_CONNECTED)
            return;

        ENetPacket *p = enet_packet_create(s.data(), s.size() + 1,
                                           ENET_PACKET_FLAG_RELIABLE);
        enet_peer_send(peer, 0, p);
    };

    auto send_orange_reply_once = [&](const char *detail) {
        if (!have_last_orange_cmd)
            return;
        if (!orange_peer || orange_peer->state != ENET_PEER_STATE_CONNECTED)
            return;

        // Adapt CamCmdLocal to send_reply_for_last_cmd signature by
        // building a temporary CamCmd (same fields)
        CamCmd tmp;
        tmp.ctrl = last_orange_cmd.ctrl;
        tmp.job_id = last_orange_cmd.job_id;
        tmp.epoch = last_orange_cmd.epoch;
        tmp.seq = last_orange_cmd.seq;
        builder.Clear();
        send_reply_for_last_cmd(builder, orange_peer, &tmp, true, 0, detail);
    };

    bool quitting = false;
    while (!quitting) {
        // ---------------------------------------------------------------------
        // 1) Consume calibration milestones (atomic state machine transition)
        //    This makes replies happen once even though we loop fast.
        // ---------------------------------------------------------------------
        {
            CalibState expected = CalibPoseReached;
            if (calib_state.compare_exchange_strong(
                    expected, CalibWaitNext, std::memory_order_acq_rel)) {
                send_orange_reply_once("ok");
            }
        }
        {
            CalibState expected = CalibDone;
            if (calib_state.compare_exchange_strong(
                    expected, CalibIdle, std::memory_order_acq_rel)) {
                send_orange_reply_once("done");
            }
        }

        // ---------------------------------------------------------------------
        // 2) Drain UI -> ENet commands
        // ---------------------------------------------------------------------
        NetCmd cmd;
        while (net_q->try_pop(cmd)) {
            switch (cmd.type) {
            case NetCmdType::ConnectOrange:
                st->orange_connecting.store(true, std::memory_order_release);
                connect_ip(orange_peer, "127.0.0.1", 3333);
                break;

            case NetCmdType::DisconnectOrange:
                st->orange_connecting.store(false, std::memory_order_release);
                disconnect_peer(orange_peer);
                break;

            case NetCmdType::ConnectShelter:
                st->shelter_connecting.store(true, std::memory_order_release);
                connect_ip(shelter_peer, "192.168.25.40", 7777);
                break;

            case NetCmdType::DisconnectShelter:
                st->shelter_connecting.store(false, std::memory_order_release);
                disconnect_peer(shelter_peer);
                break;

            case NetCmdType::SendOrangeText:
                send_text_reliable(orange_peer, cmd.text);
                break;

            case NetCmdType::SendShelterText:
                send_text_reliable(shelter_peer, cmd.text);
                break;

            case NetCmdType::Quit:
                quitting = true;
                break;
            }
        }

        // ---------------------------------------------------------------------
        // 3) Service ENet events (incoming + connect/disconnect)
        // ---------------------------------------------------------------------
        ENetEvent ev{};
        while (host && enet_host_service(host, &ev, 0) > 0) {
            switch (ev.type) {
            case ENET_EVENT_TYPE_CONNECT: {
                fprintf(stderr,
                        "[CONNECT] peer=%p state=%d orange_peer=%p "
                        "shelter_peer=%p\n",
                        (void *)ev.peer, ev.peer->state, (void *)orange_peer,
                        (void *)shelter_peer);

                if (ev.peer == orange_peer) {
                    st->orange_connected.store(true, std::memory_order_release);
                    st->orange_connecting.store(false,
                                                std::memory_order_release);
                    fprintf(stderr, "[ORANGE] connected peer=%p\n",
                            (void *)orange_peer);

                    builder.Clear();
                    send_bringup_message(builder, orange_peer);
                } else if (ev.peer == shelter_peer) {
                    st->shelter_connected.store(true,
                                                std::memory_order_release);
                    st->shelter_connecting.store(false,
                                                 std::memory_order_release);
                    fprintf(stderr, "[SHELTER] connected peer=%p\n",
                            (void *)shelter_peer);
                } else {
                    fprintf(
                        stderr,
                        "[WARN] CONNECT from unknown peer=%p — disconnecting\n",
                        (void *)ev.peer);
                    enet_peer_disconnect(ev.peer, 0);
                }
            } break;

            case ENET_EVENT_TYPE_RECEIVE: {
                // fprintf(stderr,
                //         "[RECV] peer=%p orange_peer=%p orange_connected=%d "
                //         "peer_state=%d\n",
                //         (void *)ev.peer, (void *)orange_peer,
                //         (int)st->orange_connected.load(),
                //         ev.peer ? ev.peer->state : -1);

                // // now your gating
                // if (ev.peer != orange_peer)
                //     break;
                // if (!orange_peer ||
                //     orange_peer->state != ENET_PEER_STATE_CONNECTED)
                //     break;

                // Copy packet bytes out
                std::vector<uint8_t> bytes(
                    ev.packet->data, ev.packet->data + ev.packet->dataLength);

                // Destroy packet ASAP
                enet_packet_destroy(ev.packet);

                // Parse flatbuffer
                const camnet::v1::Server *msg = nullptr;
                if (!parse_server(bytes, msg))
                    break;
                if (!msg)
                    break;

                // Orange protocol (commands)
                if (msg->kind() == camnet::v1::Kind_KindCommand) {
                    // Store last orange cmd locally for later "ok/done" replies
                    have_last_orange_cmd = true;
                    last_orange_cmd.ctrl = msg->control();
                    last_orange_cmd.job_id =
                        msg->job_id() ? msg->job_id()->str() : "";
                    last_orange_cmd.epoch = msg->epoch();
                    last_orange_cmd.seq = msg->seq();

                    // Handle the command
                    switch (msg->control()) {
                    case camnet::v1::ServerControl_OPENCAMERA:
                    case camnet::v1::ServerControl_STARTRECORDING:
                    case camnet::v1::ServerControl_STARTSTREAMING:
                    case camnet::v1::ServerControl_STOPRECORDING:
                    case camnet::v1::ServerControl_STARTTHREAD:
                    case camnet::v1::ServerControl_TAKEPICTURE: {
                        // Immediate phase reply
                        if (orange_peer &&
                            orange_peer->state == ENET_PEER_STATE_CONNECTED) {
                            builder.Clear();
                            send_phase_reply(builder, orange_peer, msg);
                        }
                    } break;

                    case camnet::v1::ServerControl_BUMBLEBEEBOARD: {
                        if (robot_rig && robot_rig->robots[0].queue) {
                            robot_rig->robots[0].queue->push(
                                ThreadMessage{CameraCalibration, nullptr});
                        }
                    } break;

                    case camnet::v1::ServerControl_GRIMLOCKBOARD: {
                        if (robot_rig && robot_rig->robots[2].queue) {
                            robot_rig->robots[2].queue->push(
                                ThreadMessage{CameraCalibration, nullptr});
                        }
                    } break;

                    case camnet::v1::ServerControl_BUMBLEBEEBALL: {
                        if (robot_rig && robot_rig->robots[0].queue) {
                            robot_rig->robots[0].queue->push(ThreadMessage{
                                GrabBallCalib, &robot_rig->balls[0]});
                        }
                    } break;

                    case camnet::v1::ServerControl_OPTIMUSBALL: {
                        if (robot_rig && robot_rig->robots[1].queue) {
                            robot_rig->robots[1].queue->push(ThreadMessage{
                                GrabBallCalib, &robot_rig->balls[1]});
                        }
                    } break;

                    case camnet::v1::ServerControl_GRIMLOCKBALL: {
                        if (robot_rig && robot_rig->robots[2].queue) {
                            robot_rig->robots[2].queue->push(ThreadMessage{
                                GrabBallCalib, &robot_rig->balls[2]});
                        }
                    } break;

                    case camnet::v1::ServerControl_NEXTPOSE: {
                        // Since calib_state is atomic, this is safe.
                        calib_state.store(CalibNextPose,
                                          std::memory_order_release);
                    } break;

                    case camnet::v1::ServerControl_TRIALTRIGGER: {
                        // WARNING: curriculum is likely shared with UI thread.
                        // If curriculum is not protected, prefer signaling via
                        // an atomic flag / queue instead of writing it here.
                        // fprintf(stderr,
                        //         "[TRIALTRIGGER] t=%lu peer=%p epoch=%u seq=%u
                        //         " "job=%s curr_state=%d\n", (unsigned
                        //         long)time(nullptr), (void *)ev.peer,
                        //         msg->epoch(), msg->seq(),
                        //         msg->job_id() ? msg->job_id()->c_str() : "",
                        //         curriculum ? curriculum->state : -1);
                        if (curriculum &&
                            curriculum->session_state == SessionRunning &&
                            curriculum->state == TR_WAIT_BALL_TRIGGER) {
                            if (curriculum->curr_mode == SingleBallTrain)
                                curriculum->state = TR_OPEN_GRIPPER;
                            else
                                curriculum->state = TR_BALL_DROP;
                        }
                    } break;

                    default:
                        break;
                    }
                }

            } break;

            case ENET_EVENT_TYPE_DISCONNECT: {
                if (ev.peer == orange_peer) {
                    st->orange_connected.store(false,
                                               std::memory_order_release);
                    st->orange_connecting.store(false,
                                                std::memory_order_release);
                    orange_peer = nullptr;
                } else if (ev.peer == shelter_peer) {
                    st->shelter_connected.store(false,
                                                std::memory_order_release);
                    st->shelter_connecting.store(false,
                                                 std::memory_order_release);
                    shelter_peer = nullptr;
                }
            } break;

            default:
                break;
            }
        }

        if (host)
            enet_host_flush(host);
        usleep(1000); // ~1ms
    }

    // Optional: request disconnect before exiting (still safe, same thread)
    if (orange_peer)
        enet_peer_disconnect(orange_peer, 0);
    if (shelter_peer)
        enet_peer_disconnect(shelter_peer, 0);

    // Mark as disconnected for UI
    st->orange_connected.store(false, std::memory_order_release);
    st->shelter_connected.store(false, std::memory_order_release);
}
