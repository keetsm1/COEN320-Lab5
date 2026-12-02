#pragma once
#include <atomic>
#include <array>
#include <pthread.h>

enum class MessageType {
    ENTER_AIRSPACE,
    EXIT_AIRSPACE,
    POSITION_UPDATE,
	REQUEST_POSITION,
	REQUEST_CHANGE_OF_HEADING,
	REQUEST_CHANGE_POSITION,
	REQUEST_CHANGE_ALTITUDE,
	REQUEST_AUGMENTED_INFO,
	CHANGE_TIME_CONSTRAINT_COLLISIONS,
	EXIT,
	COLLISION_DETECTED
};

// Radar and aircraft use this format inside the Lab4_ATC process.
// Do not send its data pointer to another process.
struct Message {
    bool header; //intra process; 1: interprocess
	MessageType type;
    int planeID;
    void* data;  // Pointer to the message data
    size_t dataSize;  // Size of the serialized data
};

typedef struct {
	int id;
	double PositionX, PositionY, PositionZ, VelocityX, VelocityY, VelocityZ;
} msg_plane_info;

typedef struct {
	int ID;
	double VelocityX, VelocityY, VelocityZ;
	double altitude;
} msg_change_heading;

typedef struct {
	double x,y,z;
} msg_change_position;

// Shared memory structure
// All three projects must use the same layout.
struct SharedMemory {
    pthread_mutex_t mutex;  // Protect the snapshot while any process reads or writes it
    msg_plane_info plane_data[100];  // Latest positions; at most 100 aircraft
    int count;  // Keep track of the number of planes in the buffer
    bool finished;  // True only after all scheduled aircraft have finished
    uint64_t timestamp;  // Time of the last radar scan, in seconds
};

// Commands and warnings carry their data by value in a QNX message.
struct Message_inter_process {
	bool header; //intra process; 1: interprocess
	MessageType type;
    int planeID;
    std::array<char, 256> data;  // Serialized command or collision data
    size_t dataSize;  // Size of the serialized data
};

