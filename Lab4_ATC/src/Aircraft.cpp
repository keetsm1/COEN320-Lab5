#include <iostream>
#include <iomanip>
#include <memory>
#include <pthread.h>
#include "Aircraft.h"
#include "ATCTimer.h"
#include <cstring>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <unistd.h>

using namespace std;

namespace {
bool inside(double x, double y, double z) {
    return isfinite(x) && isfinite(y) && isfinite(z) &&
        x >= 0 && x <= 100000 && y >= 0 && y <= 100000 && z >= 15000 && z <= 40000;
}
}

	//Coen320_Lab (Task0): Radar Channel name should contain your group name
	#define Radar "gunkeet" //attach point for AirTrafficControl
	/*#define Display_ID "display" //attach point for AirTrafficControl // You need to set this for Part 2 (Display)*/

	void* updatePositionThread(void* arg) {
		Aircraft* aircraft = static_cast<Aircraft*>(arg);
		return reinterpret_cast<void*>(aircraft->updatePosition());
	}

	// Constructor definition
	Aircraft::Aircraft(int id, double x, double y, double z, double sx, double sy, double sz, int t)
		: id(id), posX(x), posY(y), posZ(z), speedX(sx), speedY(sy), speedZ(sz), arrivalTime(t), inAirspace(true) {
		message_id = -1;
		Radar_id = -1;
		airspace = {0, 100000, 0, 100000, 15000, 40000};
		// Coen320_Lab4(Task1): You need to create a thread worker
		// Worker function: updatePositionThread
		// Worker function parameters: (void*)this
		// Thread handler id: thread_id
		//Note: you need to verify if the thread creation is successful, otherwise print the error
		int err = pthread_create(&thread_id, NULL,updatePositionThread, (void*) this);

		if (err != 0){
			cerr << "Error creating thread: " << strerror(err) << "\n";
			abort();

		}

	}

	Aircraft::~Aircraft(){};

	//Print current Aircraft data
	void Aircraft::printInitialAircraftData() const {
		cout << left 	<< setw(5) << id
								<< setw(5) << arrivalTime
								<< setw(5) << posX
								<< setw(5) << posY
								<< setw(5) << posZ
								<< setw(5) << speedX
								<< setw(5) << speedY
								<< setw(5) << speedZ
								<< "\n";
	}


	void Aircraft::changeHeading(double Vx, double Vy, double Vz) {
		// Zero stops an axis and a negative speed moves in the opposite direction.
		speedX = Vx;
		speedY = Vy;
		speedZ = Vz;
	}

	//Coen320_Lab4(Task5): Open the Radar channel for aircraft messages.
	//Coen320_Lab4(Task6): Send ENTER_AIRSPACE when the aircraft arrives.
	//Coen320_Lab4(Task7): Use QNX message passing to notify Radar.
	//Coen320_Lab4(Task0): Create a named channel so Radar can poll this aircraft.
	int Aircraft::updatePosition() {
    // Arrival times are seconds from the start of the simulation.
    if (arrivalTime > 0) sleep(arrivalTime);
    string name = "gunkeet" + to_string(id);
    name_attach_t* channel = name_attach(nullptr, name.c_str(), 0);
    if (!channel) { perror("Aircraft channel"); return 1; }
    Radar_id = name_open("gunkeet", 0);
    if (Radar_id == -1) { perror("Radar connection"); name_detach(channel, 0); return 1; }
    Message event{}; event.type = MessageType::ENTER_AIRSPACE; event.planeID = id;
    if (MsgSend(Radar_id, &event, sizeof(event), nullptr, 0) == -1) {
        perror("Aircraft arrival"); name_close(Radar_id); name_detach(channel, 0); return 1;
    }
    // A deadline keeps movement on schedule even if nobody sends a QNX message.
    auto next = chrono::steady_clock::now() + chrono::seconds(1);
    while (true) {
        auto now = chrono::steady_clock::now();
        // Move the aircraft once per second, even if no messages arrive so we know when it leaves the airspace.
        while (now >= next) {
            posX += speedX; posY += speedY; posZ += speedZ;
            next += chrono::seconds(1);
            if (!inside(posX, posY, posZ)) goto departed;
        }
        uint64_t timeout = chrono::duration_cast<chrono::nanoseconds>(next-now).count();
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &timeout, nullptr);
        union { Message local; Message_inter_process command; struct _pulse pulse; } buffer{};
        struct _msg_info info{};
        int rcvid = MsgReceive(channel->chid, &buffer, sizeof(buffer), &info);
        if (rcvid == -1) { if (errno == ETIMEDOUT || errno == EINTR) continue; perror("Aircraft receive"); break; }
        if (rcvid == 0) { if (buffer.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(buffer.pulse.scoid); continue; }
        if (info.srcmsglen == sizeof(Message) && !buffer.local.header && buffer.local.type == MessageType::REQUEST_POSITION) {
            msg_plane_info reply{id, posX, posY, posZ, speedX, speedY, speedZ};
            // Send a copy in the QNX reply; this local value disappears after the request.
            MsgReply(rcvid, 0, &reply, sizeof(reply));
            continue;
        }
        // The Computer sends commands in a separate, fixed-size message format.
        if (info.srcmsglen != sizeof(Message_inter_process) || !buffer.command.header) { MsgError(rcvid, EINVAL); continue; }
        const auto& command = buffer.command;
        int error = 0;
        if (command.type == MessageType::REQUEST_CHANGE_OF_HEADING || command.type == MessageType::REQUEST_CHANGE_ALTITUDE) {
            msg_change_heading change{};
            if (command.dataSize != sizeof(change)) error = EINVAL;
            else {
                memcpy(&change, command.data.data(), sizeof(change));
                if (command.type == MessageType::REQUEST_CHANGE_ALTITUDE) {
                    // Changing altitude must not change horizontal position or velocity.
                    if (!inside(posX, posY, change.altitude)) error = ERANGE;
                    else posZ = change.altitude;
                } else if (!isfinite(change.VelocityX) || !isfinite(change.VelocityY) || !isfinite(change.VelocityZ)) error = EINVAL;
                else changeHeading(change.VelocityX, change.VelocityY, change.VelocityZ);
            }
        } else if (command.type == MessageType::REQUEST_CHANGE_POSITION) {
            msg_change_position change{};
            if (command.dataSize != sizeof(change)) error = EINVAL;
            else { memcpy(&change, command.data.data(), sizeof(change));
                if (!inside(change.x, change.y, change.z)) error = ERANGE;
                else { posX=change.x; posY=change.y; posZ=change.z; }
            }
        } else error = ENOSYS;
        if (error) MsgError(rcvid, error); else MsgReply(rcvid, 0, nullptr, 0);
    }
departed:
    // Tell Radar before closing the aircraft's channel so it can stop polling us.
    event.type = MessageType::EXIT_AIRSPACE;
    if (MsgSend(Radar_id, &event, sizeof(event), nullptr, 0) == -1) perror("Aircraft departure");
    name_close(Radar_id);
    name_detach(channel, 0);
    return 0;
}

	int Aircraft::getArrivalTime() {
		return arrivalTime;
	}

	int Aircraft::getID(){
		return id;
	}

	//Coen320_Lab4 (Task2): look at the message creation example here
	Message Aircraft::createEnterAirspaceMessage(int planeID){
		Message msg;
		msg.type = MessageType::ENTER_AIRSPACE;
		msg.planeID = planeID;
		msg.data = 	NULL;  // Allocate dynamically and copy info data
		return msg;
	}

	//Coen320_Lab4(Task3 and 4): complete the createPositionUpdateMessage function with what you learned above
	Message Aircraft::createExitAirspaceMessage(int planeID){

		Message msg;
		msg.type = MessageType::EXIT_AIRSPACE ;// Use the correct Message type
		msg.planeID = planeID ;// Use the passed Plane ID
		msg.data = NULL;

		return msg;
	}
