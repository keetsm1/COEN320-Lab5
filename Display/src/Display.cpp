#include <iostream>
#include <cstring>
#include <utility>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstdint>
#include <time.h>
#include <sys/mman.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <fcntl.h>
#include <unistd.h>
#include "Msg_structs.h"

using namespace std;
int main() {
	//open shared mem

	int fd= shm_open("/gunkeet_tracy_radar_shm", O_RDWR, 0666);

	if (fd == -1) return 1;

    SharedMemory* shared_mem = static_cast<SharedMemory*>(
        mmap(NULL, sizeof(SharedMemory),
             PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));

    if (shared_mem == MAP_FAILED) {
        close(fd);
        return 1;
    }

    //channel creations
    name_attach_t* channel = name_attach(NULL, "display",0);

    if (channel == NULL) {
        munmap(shared_mem, sizeof(SharedMemory));
        close(fd);
        return 1;
    }


    uint64_t lastTimestamp = static_cast<uint64_t>(-1);
    auto nextDisplay = chrono::steady_clock::now();

    while(true){
        // Copy the whole radar snapshot before printing, so all fields match.
        vector<msg_plane_info> planes;
        bool finished;
        uint64_t timestamp;
        pthread_mutex_lock(&shared_mem->mutex);
        int count = max(0, min(shared_mem->count, 100));
        planes.assign(shared_mem->plane_data, shared_mem->plane_data + count);
        timestamp = shared_mem->timestamp;
        finished = shared_mem->finished;
        pthread_mutex_unlock(&shared_mem->mutex);

        // Empty airspace can be a gap before the next scheduled arrival.
        if (finished) break;
        // Show a fresh plan view every five seconds; alerts are handled separately below.
        auto now = chrono::steady_clock::now();
        if (timestamp != lastTimestamp && now >= nextDisplay) {
            lastTimestamp = timestamp;
            nextDisplay = now + chrono::seconds(5);
            cout << "\n =======AIRSPACE============\n";
            cout << "Timestamp: " << timestamp << "\n";
            cout << "Aircraft in airspace: " << count << "\n";
            for (const auto& plane : planes) {
                cout << "ID: " << plane.id << " X: " << plane.PositionX
                     << " Y: " << plane.PositionY << " Z: " << plane.PositionZ
                     << " | Vx: " << plane.VelocityX << " Vy: " << plane.VelocityY
                     << " Vz: " << plane.VelocityZ << "\n";
            }
            cout << flush;
        }

    	  Message_inter_process msg{};
	            uint64_t timeout = 200000000ULL;

    	        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeout, NULL);

    	        int rcvid = MsgReceive(channel->chid, &msg, sizeof(msg), NULL);

    	        if (rcvid > 0) {

	                if (msg.type == MessageType::REQUEST_AUGMENTED_INFO && msg.dataSize == sizeof(msg_plane_info)) {
                        msg_plane_info plane;
                        memcpy(&plane, msg.data.data(), sizeof(plane));
                        cout << "Aircraft details: ID " << plane.id << " position ("
                             << plane.PositionX << ", " << plane.PositionY << ", " << plane.PositionZ
                             << ") velocity (" << plane.VelocityX << ", " << plane.VelocityY
                             << ", " << plane.VelocityZ << ") approximate FL "
                             << plane.PositionZ / 100.0 << "\n" << flush;
                    } else if (msg.type == MessageType::COLLISION_DETECTED && msg.dataSize <= msg.data.size()) {

	                using Pair = pair<int, int>;

    	                for (size_t i = 0; i < msg.dataSize / sizeof(Pair); i++) {

    	                    Pair pair;

    	                    memcpy(&pair, msg.data.data() + i * sizeof(Pair), sizeof(Pair));

	                    cout << "*** COLLISION WARNING: Aircraft " << pair.first << " and " << pair.second << " ***\n" << flush;
    	                }
    	            }

    	            int reply = 0;
    	            MsgReply(rcvid, 0, &reply, sizeof(reply));

    	        } else if (rcvid == 0) {

    	            struct _pulse pulse{};
    	            memcpy(&pulse, &msg, sizeof(pulse));

    	            if (pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(pulse.scoid);

    	        } else if (errno != ETIMEDOUT && errno != EINTR) {
    	            break;
    	        }
    	    }

    	    name_detach(channel, 0);
    	    munmap(shared_mem, sizeof(SharedMemory));
    	    close(fd);

    	    return 0;
}

