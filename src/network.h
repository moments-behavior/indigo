#ifndef INDIGO_NETWORK
#define INDIGO_NETWORK
#include "ctrl_generated.h"
#include "flatbuffers/flatbuffer_builder.h"
#include <enet/enet.h>
#include <functional>
#include <iostream>

struct EnetContext {
    ENetHost *m_pNetwork = NULL;
    float m_IncomingKb = 0.0f; /// Usually refered to as Rx	(Recieve rate)
    float m_OutgoingKb = 0.0f; /// Usually refered to as Tx (Transmit rate)
    float m_SecondTimer = 0.0f;
};

bool enet_initialize(EnetContext *enet_context, uint16_t external_port_number,
                     size_t max_peers) {
    ENetAddress address;
    address.host = ENET_HOST_ANY;
    address.port = external_port_number;

    enet_context->m_pNetwork = enet_host_create(
        (external_port_number == 0)
            ? NULL
            : &address, // the address at which other peers may connect to this
                        // host. If NULL, then no peers may connect to the host.
        max_peers, // the maximum number of peers that should be allocated for
                   // the host.
        1,         // the maximum number of channels allowed; if 0, then this is
                   // equivalent to ENET_PROTOCOL_MAXIMUM_CHANNEL_COUNT
        0, // downstream bandwidth of the host in bytes/second; if 0, ENet will
           // assume unlimited bandwidth.
        0); // upstream bandwidth of the host in bytes/second; if 0, ENet will
            // assume unlimited bandwidth.

    if (enet_context->m_pNetwork == NULL) {
        printf("Unable to initialize Network Host!");
        return false;
    }

    return true;
}

void enet_release(EnetContext *enet_context) {
    if (enet_context->m_pNetwork != NULL) {
        enet_host_destroy(enet_context->m_pNetwork);
        enet_context->m_pNetwork = NULL;

        enet_context->m_IncomingKb = 0.0f;
        enet_context->m_OutgoingKb = 0.0f;
        enet_context->m_SecondTimer = 0.0f;
    }
}

ENetPeer *connect_peer(EnetContext *enet_context, uint8_t ip_part1,
                       uint8_t ip_part2, uint8_t ip_part3, uint8_t ip_part4,
                       uint16_t port_number) {
    if (enet_context->m_pNetwork != NULL) {
        ENetAddress address;
        address.port = port_number;

        // Host IP4 address must be condensed into a 32 bit integer
        address.host =
            (ip_part4 << 24) | (ip_part3 << 16) | (ip_part2 << 8) | (ip_part1);

        ENetPeer *peer =
            enet_host_connect(enet_context->m_pNetwork, &address, 2, 0);
        if (peer == NULL) {
            printf("Unable to connect to peer: %d.%d.%d.%d:%d", ip_part1,
                   ip_part2, ip_part3, ip_part4, port_number);
        }

        return peer;
    } else {
        printf("Unable to connect to peer: Network not initialized!");
        return NULL;
    }
}

void service_network(EnetContext *enet_context, float dt,
                     std::function<void(const ENetEvent &)> callback) {
    if (enet_context->m_pNetwork != NULL) {
        // Handle all incoming packets & send any packets awaiting dispatch
        ENetEvent event;
        while (enet_host_service(enet_context->m_pNetwork, &event, 0) > 0) {
            callback(event);
        }

        // Update Transmit / Recieve bytes per second
        enet_context->m_SecondTimer += dt;
        if (enet_context->m_SecondTimer >= 1.0f) {
            enet_context->m_SecondTimer = 0.0f;

            enet_context->m_IncomingKb =
                float(enet_context->m_pNetwork->totalReceivedData /
                      128.0); // - 8 bits in a byte and 1024 bits in a KiloBit
            enet_context->m_OutgoingKb =
                float(enet_context->m_pNetwork->totalSentData / 128.0);
            enet_context->m_pNetwork->totalReceivedData = 0;
            enet_context->m_pNetwork->totalSentData = 0;
        }
    } else {
        printf("Unable to service network: Network not initialized!");
    }
}

void send_bringup_message(flatbuffers::FlatBufferBuilder &builder,
                          ENetPeer *server_connection) {

    using namespace camnet::v1;
    auto sid = builder.CreateString("indigo");
    auto br = CreateBringupMessage(builder, sid, 0);

    auto rep = CreateReplyInfo(builder,
                               true,                          // ok
                               0,                             // code
                               builder.CreateString("hello"), // detail
                               br,                            // bringup
                               sid                            // server_id
    );

    auto srv = CreateServer(builder, Kind_KindReply, ServerControl_NONE,
                            /*job_id*/ 0, /*epoch*/ 0, /*seq*/ 0,
                            CommandBody_NONE, 0, rep);
    builder.Finish(srv);

    ENetPacket *enet_packet =
        enet_packet_create(builder.GetBufferPointer(), builder.GetSize(), 0);
    enet_peer_send(server_connection, 0, enet_packet);
}

void send_phase_reply(flatbuffers::FlatBufferBuilder &builder,
                      ENetPeer *server_connection,
                      const camnet::v1::Server *cmd, bool ok = true,
                      int code = 0, const char *detail = "ok") {
    using namespace camnet::v1;
    auto sid = builder.CreateString("indigo");
    auto det = builder.CreateString(detail ? detail : "");

    auto rep = CreateReplyInfo(builder, ok, code, det,
                               /*bringup*/ 0, sid);

    // Preserve job/epoch/seq from command (if present)
    flatbuffers::Offset<flatbuffers::String> jid =
        cmd->job_id() ? builder.CreateString(cmd->job_id()->str())
                      : flatbuffers::Offset<flatbuffers::String>{};

    auto srv = CreateServer(builder, Kind_KindReply, cmd->control(), jid,
                            cmd->epoch(), cmd->seq(), CommandBody_NONE, 0, rep);
    builder.Finish(srv);

    ENetPacket *enet_packet =
        enet_packet_create(builder.GetBufferPointer(), builder.GetSize(), 0);
    enet_peer_send(server_connection, 0, enet_packet);
}

struct CamCmd {
    camnet::v1::ServerControl ctrl;
    std::string job_id;
    uint32_t epoch;
    uint32_t seq;
};

void send_reply_for_last_cmd(flatbuffers::FlatBufferBuilder &builder,
                             ENetPeer *server_connection, CamCmd *g_last_cmd,
                             bool ok = true, int code = 0,
                             const char *detail = "ok") {
    using namespace camnet::v1;
    auto jid = builder.CreateString(g_last_cmd->job_id);
    auto sid = builder.CreateString("indigo");
    auto det = builder.CreateString(detail ? detail : "");

    auto rep = CreateReplyInfo(builder, ok, code, det,
                               /*bringup*/ 0, sid);

    auto srv = CreateServer(builder, Kind_KindReply, g_last_cmd->ctrl, jid,
                            g_last_cmd->epoch, g_last_cmd->seq,
                            CommandBody_NONE, 0, rep);
    builder.Finish(srv);

    ENetPacket *enet_packet =
        enet_packet_create(builder.GetBufferPointer(), builder.GetSize(), 0);
    enet_peer_send(server_connection, 0, enet_packet);
    std::cout << "send_reply: " << g_last_cmd->ctrl << std::endl;
}

bool parse_server(const std::vector<uint8_t> &bytes,
                  const camnet::v1::Server *&out) {
    out = nullptr;
    if (bytes.empty())
        return false;
    flatbuffers::Verifier v(bytes.data(), bytes.size());
    if (!camnet::v1::VerifyServerBuffer(v))
        return false;
    out = camnet::v1::GetServer(bytes.data());
    return out != nullptr;
}
#endif
