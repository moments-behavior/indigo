#ifndef INDIGO_NETWORK
#define INDIGO_NETWORK
#include "ctrl_generated.h"
#include "flatbuffers/flatbuffer_builder.h"
#include "utility.h"
#include <atomic>
#include <enet/enet.h>
#include <string_view>

enum class NetCmdType {
    ConnectOrange,
    DisconnectOrange,
    ConnectShelter,
    DisconnectShelter,
    SendOrangeText,
    SendShelterText,
    Quit,
};

struct NetCmd {
    NetCmdType type;
    std::string text; // for Send*Text; empty otherwise
};

struct NetStatus {
    std::atomic<bool> orange_connected{false};
    std::atomic<bool> shelter_connected{false};
    std::atomic<bool> orange_connecting{false};
    std::atomic<bool> shelter_connecting{false};
};

struct CamCmd {
    camnet::v1::ServerControl ctrl;
    std::string job_id;
    uint32_t epoch;
    uint32_t seq;
};

// Adjust if your NetCmd uses std::string as shown earlier
inline void send_shelter_text(TSQueue<NetCmd> &netq, std::string_view msg) {
    netq.push(NetCmd{NetCmdType::SendShelterText, std::string(msg)});
}

inline void shelter_dispense_ul(TSQueue<NetCmd> &netq, int ul) {
    char buf[64];
    snprintf(buf, sizeof(buf), "dispense;r1;%d\n", ul);
    send_shelter_text(netq, buf);
}

inline void shelter_sound(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "sound");
}

inline void shelter_entry_door_open(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Open Door");
}

inline void shelter_entry_door_close(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Close Door");
}

inline void shelter_ball_door_toggle(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Ball Door Toggle");
}

inline void shelter_ball_door_open(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Ball Door Open");
}

inline void shelter_ball_door_close(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Ball Door Close");
}

inline void shelter_restart_motors(TSQueue<NetCmd> &netq) {
    send_shelter_text(netq, "Restart Motors");
}

void send_bringup_message(flatbuffers::FlatBufferBuilder &builder,
                          ENetPeer *server_connection);

void send_phase_reply(flatbuffers::FlatBufferBuilder &builder,
                      ENetPeer *server_connection,
                      const camnet::v1::Server *cmd, bool ok = true,
                      int code = 0, const char *detail = "ok");

void send_reply_for_last_cmd(flatbuffers::FlatBufferBuilder &builder,
                             ENetPeer *server_connection, CamCmd *g_last_cmd,
                             bool ok = true, int code = 0,
                             const char *detail = "ok");

bool parse_server(const std::vector<uint8_t> &bytes,
                  const camnet::v1::Server *&out);

#endif
