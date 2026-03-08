#include "network.h"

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
                      const camnet::v1::Server *cmd, bool ok, int code,
                      const char *detail) {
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

void send_reply_for_last_cmd(flatbuffers::FlatBufferBuilder &builder,
                             ENetPeer *server_connection, CamCmd *g_last_cmd,
                             bool ok, int code, const char *detail) {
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
