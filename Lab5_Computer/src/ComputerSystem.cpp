#include "ComputerSystem.h"
#include <sys/mman.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <fcntl.h>
#include <unistd.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <chrono>
#include <algorithm>
#include <fstream>

using namespace std;
ComputerSystem::ComputerSystem() : shm_fd(-1), shared_mem(nullptr) {}
ComputerSystem::~ComputerSystem() {
    joinThread();
    if (shared_mem) munmap(shared_mem, sizeof(*shared_mem));
    if (shm_fd != -1) close(shm_fd);
}
bool ComputerSystem::startMonitoring() {
    // Readers need write access to lock the process-shared mutex.
    shm_fd = shm_open("/gunkeet_tracy_radar_shm", O_RDWR, 0666);
    if (shm_fd == -1) { perror("Radar shared memory (start Lab4_ATC first)"); return false; }
    shared_mem = static_cast<SharedMemory*>(mmap(nullptr, sizeof(SharedMemory), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0));
    if (shared_mem == MAP_FAILED) { shared_mem = nullptr; perror("Computer mmap"); return false; }
    monitorThread = thread(&ComputerSystem::monitorAirspace, this);
    return true;
}
void ComputerSystem::joinThread() { if (monitorThread.joinable()) monitorThread.join(); }
void ComputerSystem::setPredictionTime(int seconds) {
    // The console and monitor run on different threads.
    timeConstraintCollisionFreq.store(seconds);
}
void ComputerSystem::monitorAirspace() {
    ofstream history("airspace_history.log", ios::app);
    if (!history) cerr << "Cannot open airspace_history.log\n";
    auto nextHistory = chrono::steady_clock::now() + chrono::seconds(30);
    while (true) {
        vector<msg_plane_info> planes;
        bool finished;
        uint64_t timestamp;
        // Copy everything under the shared mutex, then release it before doing IPC.
        pthread_mutex_lock(&shared_mem->mutex);
        int count = max(0, min(shared_mem->count, 100));
        planes.assign(shared_mem->plane_data, shared_mem->plane_data + count);
        finished = shared_mem->finished;
        timestamp = shared_mem->timestamp;
        pthread_mutex_unlock(&shared_mem->mutex);
        // A snapshot can be empty between arrivals; only finished ends monitoring.
        if (finished) break;
        // Save complete snapshots every 30 seconds, including empty intervals.
        auto now = chrono::steady_clock::now();
        if (now >= nextHistory) {
            if (history) {
                history << "Time " << timestamp << " aircraft " << planes.size() << '\n';
                for (const auto& p : planes) {
                    history << p.id << ' ' << p.PositionX << ' ' << p.PositionY << ' ' << p.PositionZ
                            << ' ' << p.VelocityX << ' ' << p.VelocityY << ' ' << p.VelocityZ << '\n';
                }
                history.flush();
            }
            do { nextHistory += chrono::seconds(30); } while (nextHistory <= now);
        }
        // COEN320 Task 3.4: check every pair for a predicted collision.
        vector<pair<int,int>> pairs;
        int predictionTime = timeConstraintCollisionFreq.load();
        for (size_t i=0; i<planes.size(); ++i) for (size_t j=i+1; j<planes.size(); ++j) {
            const auto& a = planes[i];
            const auto& b = planes[j];
            // Check the operator's selected time as well as the fixed 180-second alarm window.
            bool atSelectedTime =
                abs((a.PositionX-b.PositionX)+(a.VelocityX-b.VelocityX)*predictionTime) < CONSTRAINT_X &&
                abs((a.PositionY-b.PositionY)+(a.VelocityY-b.VelocityY)*predictionTime) < CONSTRAINT_Y &&
                abs((a.PositionZ-b.PositionZ)+(a.VelocityZ-b.VelocityZ)*predictionTime) < CONSTRAINT_Z;
            if (checkAxes(a, b) || atSelectedTime) {
                // stderr can be redirected so warnings do not interrupt the operator prompt.
                cerr << "Collision predicted between " << planes[i].id << " and " << planes[j].id << endl;
                pairs.emplace_back(planes[i].id, planes[j].id);
            }
        }
        // COEN320 Task 3.5: send collision pairs to Display.
        // Send in batches so a busy airspace cannot overflow the QNX message.
        const size_t perMessage = 256 / sizeof(pair<int,int>);
        for (size_t i=0; i<pairs.size(); i+=perMessage) {
            Message_inter_process msg{}; msg.header=true; msg.type=MessageType::COLLISION_DETECTED;
            msg.dataSize=min(perMessage, pairs.size()-i)*sizeof(pairs[0]);
            memcpy(msg.data.data(), pairs.data()+i, msg.dataSize);
            sendCollisionToDisplay(msg);
        }
        this_thread::sleep_for(chrono::seconds(1));
    }
}
bool ComputerSystem::checkAxes(msg_plane_info plane1, msg_plane_info plane2) {
    // COEN320 Task 3.4
    // A collision is defined as two planes entering the defined airspace constraints within the time constraint
    // You need to implement the logic to check if plane1 and plane2 will collide within the time constraint
    // Return true if they will collide, false otherwise
    // A simple approach is to just check if their positions will be within the defined constraints (e.g., 3000, 3000, 1000)
    // A more accurate approach would involve calculating their future positions based on their velocities
    // and checking if those future positions will be within the defined constraints within the time constraint
	//this loop will predict what is going to happen for the next 180 seconds.
	for (int t = 0; t<= 180; t++){
		double x1 = plane1.PositionX + plane1.VelocityX * t;
		double y1 = plane1.PositionY + plane1.VelocityY * t;
		double z1 = plane1.PositionZ + plane1.VelocityZ * t;

		double x2 = plane2.PositionX + plane2.VelocityX * t;
		double y2 = plane2.PositionY + plane2.VelocityY * t;
		double z2 = plane2.PositionZ + plane2.VelocityZ * t;

		//if the planes are together less than 3k ft apart on x , less than 3k apart on y and less than 1k apart on z-> collision predicted
		if (abs(x1-x2)< 3000 && abs(y1-y2)< 3000 && abs(z1-z2)< 1000){
			return true; //collision predicted
		}
	}
    return false; // No collision predicted within the time limit.
}


void ComputerSystem::sendCollisionToDisplay(const Message_inter_process& msg) {
    int coid = name_open("display", 0);
    if (coid == -1) return;
    uint64_t timeout=500000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &timeout, nullptr);
    if (MsgSend(coid, &msg, sizeof(msg), nullptr, 0) == -1) perror("Display warning");
    name_close(coid);
}
