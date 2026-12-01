#include <iostream>
#include <cstring>
#include <utility>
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

	int fd= shm_open("/gunkeet_tracy_radar_shm", O_RDONLY, 0666);

	if (fd == -1) return 1;

    SharedMemory* shared_mem = static_cast<SharedMemory*>(
        mmap(NULL, sizeof(SharedMemory),
             PROT_READ, MAP_SHARED, fd, 0));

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


    bool started= false;

    while(true){
    	//display positions:

    	if(!shared_mem-> is_empty.load()){
    		started = true;
    		std::cout<< "\n =======AIRSPACE============\n";

    		for (int i = 0 ; i< shared_mem->count && i<100; i++){
    			msg_plane_info plane = shared_mem-> plane_data[i];

                std::cout << "Timestamp: " << shared_mem->timestamp << "\n";
                std::cout << "Aircraft in airspace: " << shared_mem->count << "\n";

                std::cout << "ID: " << plane.id << " X: " << plane.PositionX  << " Y: " << plane.PositionY << " Z: " << plane.PositionZ << "| Vx: "<< plane.VelocityX
                    << " Vy:" << plane.VelocityY << " Vz:" << plane.VelocityZ << "\n";
    		}
    	}else if(started){
    		break;
    	}

    	  Message_inter_process msg{};
    	        uint64_t timeout = 1000000000ULL;

    	        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeout, NULL);

    	        int rcvid = MsgReceive(channel->chid, &msg, sizeof(msg), NULL);

    	        if (rcvid > 0) {

    	            if (msg.type == MessageType::COLLISION_DETECTED && msg.dataSize <= msg.data.size()) {

    	                using Pair = std::pair<int, int>;

    	                for (size_t i = 0; i < msg.dataSize / sizeof(Pair); i++) {

    	                    Pair pair;

    	                    memcpy(&pair, msg.data.data() + i * sizeof(Pair), sizeof(Pair));

    	                    std::cout << "*** COLLISION WARNING: Aircraft " << pair.first << " and " << pair.second << " ***\n";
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

