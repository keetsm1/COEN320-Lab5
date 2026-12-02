#include "Radar.h"
#include <sys/neutrino.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <iostream>
#include <chrono>
#include <vector>

using namespace std;

static const char* SHM = "/gunkeet_tracy_radar_shm";
Radar::Radar() : Radar_channel(nullptr), stopThreads(false) {
    // COEN320 Lab4_5 Task 2.2: initialize the shared-memory snapshot.
    // Remove any shared-memory name left behind by an earlier run.
    shm_unlink(SHM);
    shm_fd = shm_open(SHM, O_CREAT | O_EXCL | O_RDWR, 0666);
    if (shm_fd == -1 || ftruncate(shm_fd, sizeof(SharedMemory)) == -1) { perror("Radar shared memory"); abort(); }
    sharedMemPtr = static_cast<SharedMemory*>(mmap(nullptr, sizeof(SharedMemory), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0));
    if (sharedMemPtr == MAP_FAILED) { perror("Radar mmap"); abort(); }
    memset(sharedMemPtr, 0, sizeof(*sharedMemPtr));
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);

    // Computer and Display are separate processes, so an ordinary mutex is not enough, we need a process-shared mutex.
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
    if (pthread_mutex_init(&sharedMemPtr->mutex, &attr)) { cerr << "Shared mutex initialization failed\n"; abort(); }
    pthread_mutexattr_destroy(&attr);
    Radar_channel = name_attach(nullptr, "gunkeet", 0);
    if (!Radar_channel) { perror("Radar channel"); abort(); }

	// Start threads for listening to airspace events and polling aircraft.
    Arrival_Departure = thread(&Radar::ListenAirspaceArrivalAndDeparture, this);
    UpdatePosition = thread(&Radar::ListenUpdatePosition, this);
}
Radar::~Radar() { finish(); }
void Radar::finish() {
    if (stopThreads.exchange(true)) return;
    if (Arrival_Departure.joinable()) Arrival_Departure.join();
    if (UpdatePosition.joinable()) UpdatePosition.join();

	// An empty airspace may be a gap; only signal finished after all aircraft join.
    pthread_mutex_lock(&sharedMemPtr->mutex);
    sharedMemPtr->count = 0;
    sharedMemPtr->finished = true;
    pthread_mutex_unlock(&sharedMemPtr->mutex);

	// Existing readers can still see the finished flag through their mappings.
    if (shm_unlink(SHM) == -1) perror("Radar shared memory unlink");
    name_detach(Radar_channel, 0);
    munmap(sharedMemPtr, sizeof(*sharedMemPtr));
    close(shm_fd);
}
// Listen for aircraft entering or leaving the airspace.
void Radar::ListenAirspaceArrivalAndDeparture() {
    while (!stopThreads) {
        union { Message msg; struct _pulse pulse; } incoming{};
        // Wake periodically so this thread can stop even when no aircraft send messages.
        uint64_t timeout = 200000000ULL;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr);
        int rcvid = MsgReceive(Radar_channel->chid, &incoming, sizeof(incoming), nullptr);
        if (rcvid < 0) { if (errno != ETIMEDOUT && errno != EINTR) perror("Radar receive"); continue; }
        if (rcvid == 0) { if (incoming.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(incoming.pulse.scoid); continue; }
        {
            lock_guard<mutex> lock(airspaceMutex);
            if (incoming.msg.type == MessageType::ENTER_AIRSPACE) planesInAirspace.insert(incoming.msg.planeID);
            else if (incoming.msg.type == MessageType::EXIT_AIRSPACE) planesInAirspace.erase(incoming.msg.planeID);
        }
        MsgReply(rcvid, 0, nullptr, 0);
    }
}
// COEN320 Lab4_5 Task 2.1: poll aircraft and write their data to shared memory.
void Radar::ListenUpdatePosition() {
    const auto start = chrono::steady_clock::now();
    while (!stopThreads) {
        // Poll once per second and use a copy of the IDs so arrivals can continue.
        this_thread::sleep_for(chrono::seconds(1));
        vector<int> ids;
        { lock_guard<mutex> lock(airspaceMutex); ids.assign(planesInAirspace.begin(), planesInAirspace.end()); }
        vector<msg_plane_info> snapshot;
        for (int id : ids) {
            string name = "gunkeet" + to_string(id);
            int coid = name_open(name.c_str(), 0);
            if (coid == -1) continue;
            Message request{}; request.type = MessageType::REQUEST_POSITION; request.planeID = id;
            msg_plane_info reply{};

			// A bounded send prevents a departing aircraft from holding up shutdown.
            uint64_t timeout = 500000000ULL;
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &timeout, nullptr);

			// The reply is a copy of the aircraft data, not a pointer to its memory.
            if (MsgSend(coid, &request, sizeof(request), &reply, sizeof(reply)) != -1 && snapshot.size() < 100) snapshot.push_back(reply);
            name_close(coid);
        }

        // Hold the shared mutex while replacing the complete snapshot.
        pthread_mutex_lock(&sharedMemPtr->mutex);
        sharedMemPtr->count = snapshot.size();
        for (size_t i=0; i<snapshot.size(); ++i) sharedMemPtr->plane_data[i] = snapshot[i];
        sharedMemPtr->timestamp = chrono::duration_cast<chrono::seconds>(chrono::steady_clock::now()-start).count();
        pthread_mutex_unlock(&sharedMemPtr->mutex);
    }
}