#pragma once
#include <atomic>
#include <thread>
#include <sys/dispatch.h>
#include "Msg_structs.h"
class ComputerSystem;
class CommunicationsSystem {
public:
    explicit CommunicationsSystem(ComputerSystem& computer);
    ~CommunicationsSystem();
private:
    void run();
    name_attach_t* channel;
    std::atomic<bool> stopping;
    std::thread worker;
    ComputerSystem& computer;
};
