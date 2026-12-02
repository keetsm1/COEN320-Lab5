#include "CommunicationsSystem.h"
#include "ComputerSystem.h"
#include <sys/neutrino.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace std;
CommunicationsSystem::CommunicationsSystem(ComputerSystem& computer)
    : channel(name_attach(nullptr, "gunkeet_computer", 0)), stopping(false), computer(computer) {
    if (!channel) { perror("Computer channel"); abort(); }
    worker = thread(&CommunicationsSystem::run, this);
}
CommunicationsSystem::~CommunicationsSystem() {
    stopping = true;
    if (worker.joinable()) worker.join();
    name_detach(channel, 0);
}
void CommunicationsSystem::run() {
    while (!stopping) {
        union { Message_inter_process msg; struct _pulse pulse; } incoming{};
        // A short receive timeout lets the worker notice shutdown while it is idle.
        uint64_t timeout = 200000000ULL;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr);
        struct _msg_info info{};
        int rcvid = MsgReceive(channel->chid, &incoming, sizeof(incoming), &info);
        if (rcvid < 0) { if (errno != ETIMEDOUT && errno != EINTR) perror("Computer receive"); continue; }
        if (rcvid == 0) { if (incoming.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(incoming.pulse.scoid); continue; }
        if (info.srcmsglen != sizeof(Message_inter_process)) { MsgError(rcvid, EINVAL); continue; }
        if (incoming.msg.type == MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS) {
            int seconds;
            if (incoming.msg.dataSize != sizeof(seconds)) { MsgError(rcvid, EINVAL); continue; }
            memcpy(&seconds, incoming.msg.data.data(), sizeof(seconds));
            if (seconds < 0) { MsgError(rcvid, EINVAL); continue; }
            computer.setPredictionTime(seconds);
            MsgReply(rcvid, 0, nullptr, 0);
            continue;
        }
        // Each aircraft has its own named QNX message channel.
        string name = "gunkeet" + to_string(incoming.msg.planeID);
        int coid = name_open(name.c_str(), 0);
        if (coid == -1) { MsgError(rcvid, ESRCH); continue; }
        if (incoming.msg.type == MessageType::REQUEST_AUGMENTED_INFO) {
            // Ask the aircraft for a fresh reading, then send the copied value to Display.
            Message request{};
            request.type = MessageType::REQUEST_POSITION;
            request.planeID = incoming.msg.planeID;
            msg_plane_info reading{};
            timeout = 1000000000ULL;
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &timeout, nullptr);
            int result = MsgSend(coid, &request, sizeof(request), &reading, sizeof(reading));
            int error = errno;
            name_close(coid);
            if (result == -1) { MsgError(rcvid, error); continue; }
            int display = name_open("display", 0);
            if (display == -1) { MsgError(rcvid, ENODEV); continue; }
            Message_inter_process reply{};
            reply.header = true;
            reply.type = MessageType::REQUEST_AUGMENTED_INFO;
            reply.planeID = reading.id;
            reply.dataSize = sizeof(reading);
            memcpy(reply.data.data(), &reading, sizeof(reading));
            timeout = 1000000000ULL;
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &timeout, nullptr);
            result = MsgSend(display, &reply, sizeof(reply), nullptr, 0);
            error = errno;
            name_close(display);
            if (result == -1) MsgError(rcvid, error); else MsgReply(rcvid, 0, nullptr, 0);
            continue;
        }
        // Wait for the aircraft's reply before telling the operator the command succeeded.
        timeout = 1000000000ULL;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &timeout, nullptr);
        int result = MsgSend(coid, &incoming.msg, sizeof(incoming.msg), nullptr, 0);
        int error = errno;
        name_close(coid);
        if (result == -1) MsgError(rcvid, error); else MsgReply(rcvid, 0, nullptr, 0);
    }
}
