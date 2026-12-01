#include "CommunicationsSystem.h"
#include <sys/neutrino.h>
#include <cerrno>

CommunicationsSystem::CommunicationsSystem(){
	name_attach_t* channel = name_attach(NULL, "gunkeet_computer", 0);

	if (channel == NULL){
		perror("Channel Creation Failed");
		return;
	}

	Communications_System = std::thread(&CommunicationsSystem::HandleCommunications, this, channel);
}

CommunicationsSystem::~CommunicationsSystem() {

    if (Communications_System.joinable()) {
        Communications_System.join();
    }
}


void CommunicationsSystem::HandleCommunications(name_attach_t* channel){
	while(true){
		Message_inter_process msg{};

		int rcvid = MsgReceive(channel -> chid, &msg, sizeof(msg), NULL);

		if (rcvid < 0 ){
			break;
		}

		if (rcvid == 0 ){
			continue;
		}

		if(msg.type == MessageType::EXIT){
			MsgReply(rcvid, 0, 0 , 0);
		}

		if (messageAircraft(msg) == -1){
            MsgError(rcvid, EIO);
		}else{
            MsgReply(rcvid, 0, 0, 0);

		}

	}

	name_detach(channel,0);
}

int CommunicationsSystem::messageAircraft(const Message_inter_process& msg){
	std::string planeChannel = "gunkeet" + std::to_string(msg.planeID);

	int coid = name_open(planeChannel.c_str(),0);

	if(coid==-1){
        perror("Aircraft connection failed");
        return -1;
	}

    int status = MsgSend(coid, &msg, sizeof(msg), 0, 0);

    name_close(coid);

    return status;
}
