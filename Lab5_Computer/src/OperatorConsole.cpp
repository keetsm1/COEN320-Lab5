#include "OperatorConsole.h"
#include <sys/neutrino.h>
#include <cstring>
#include <cstdio>
#include <sys/select.h>
#include <unistd.h>
#include <cerrno>
#include <cmath>
#include <sstream>
#include <string>
#include <fstream>

using namespace std;

//op constructor creates seperate thread so that wiating for user input does not interrupt radar simulation.
OperatorConsole::OperatorConsole(){
	Operator_Console = thread(
			&OperatorConsole::HandleConsoleInputs, this);
}

//destructor waits for console thread to finsh
OperatorConsole::~OperatorConsole(){
	// Stop waiting for input before joining the console thread.
	stopping = true;
	if(Operator_Console.joinable()){
		Operator_Console.join();
	}
}


void OperatorConsole::HandleConsoleInputs() {
    int coid = name_open("gunkeet_computer", 0);
    if (coid == -1) { perror("Computer connection"); return; }
    // Keep an audit of requests, including malformed commands.
    ofstream commandLog("operator_commands.log", ios::app);
    if (!commandLog) cerr << "Cannot open operator_commands.log\n";
    cout << "Type help for commands.\nEnter command: " << flush;
    string line;
    while (!stopping) {
        // Wake regularly so the console can exit after the last aircraft, even with no input.
        fd_set readset; FD_ZERO(&readset); FD_SET(STDIN_FILENO, &readset);
        timeval timeout{0, 200000};
        int ready = select(STDIN_FILENO + 1, &readset, nullptr, nullptr, &timeout);
        if (ready < 0) { if (errno == EINTR) continue; perror("Console input"); break; }
        if (!ready) continue;
        char c; ssize_t n = read(STDIN_FILENO, &c, 1);
        if (n <= 0) break;
        if (c != '\n') { line += c; continue; }
        // Parse one whole line so malformed input does not break the next command.
        if (commandLog && !line.empty()) { commandLog << line << endl; }
        istringstream input(line); line.clear();
        string command, extra; input >> command;
        Message_inter_process msg{}; msg.header = true;
        bool valid = false;
        if (command == "help") {
            if (!(input >> extra)) cout << "heading <aircraft-id> <vx> <vy> <vz>\naltitude <aircraft-id> <z>\nposition <aircraft-id> <x> <y> <z>\ninfo <aircraft-id>\npredict <seconds>\nhelp\n";
            else cout << "Invalid command. Type help for syntax.\n";
        } else if (command == "predict") {
            int seconds = -1;
            valid = bool(input >> seconds) && seconds >= 0 && !(input >> extra);
            msg.type = MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS;
            msg.dataSize = sizeof(seconds);
            memcpy(msg.data.data(), &seconds, sizeof(seconds));
        } else if (command == "info") {
            valid = bool(input >> msg.planeID) && msg.planeID > 0 && !(input >> extra);
            msg.type = MessageType::REQUEST_AUGMENTED_INFO;
        } else if (command == "heading" || command == "altitude") {
            msg_change_heading change{};
            if (command == "heading") {
                valid = bool(input >> change.ID >> change.VelocityX >> change.VelocityY >> change.VelocityZ) && isfinite(change.VelocityX) && isfinite(change.VelocityY) && isfinite(change.VelocityZ);
                msg.type = MessageType::REQUEST_CHANGE_OF_HEADING;
            } else {
                valid = bool(input >> change.ID >> change.altitude) && isfinite(change.altitude);
                msg.type = MessageType::REQUEST_CHANGE_ALTITUDE;
            }
            valid = valid && change.ID > 0 && !(input >> extra);
            msg.planeID = change.ID; msg.dataSize = sizeof(change); memcpy(msg.data.data(), &change, sizeof(change));
        } else if (command == "position") {
            msg_change_position change{};
            valid = bool(input >> msg.planeID >> change.x >> change.y >> change.z) && msg.planeID > 0 && isfinite(change.x) && isfinite(change.y) && isfinite(change.z) && !(input >> extra);
            msg.type = MessageType::REQUEST_CHANGE_POSITION; msg.dataSize = sizeof(change); memcpy(msg.data.data(), &change, sizeof(change));
        }
        if (valid) {
            if (MsgSend(coid, &msg, sizeof(msg), nullptr, 0) == -1) {
                if (errno == ESRCH || errno == ENOENT || errno == ETIMEDOUT) cout << "Aircraft unavailable.\n";
                else if (errno == ERANGE) cout << "Position is outside the airspace (x/y 0-100000, z 15000-40000).\n";
                else cout << "Command failed: " << strerror(errno) << "\n";
            } else if (command == "predict") cout << "Prediction time updated.\n";
            else if (command == "info") cout << "Aircraft details sent to Display.\n";
            else cout << "Command accepted by aircraft " << msg.planeID << ".\n";
        } else if (command != "help") cout << "Invalid command. Type help for syntax.\n";
        cout << "Enter command: " << flush;
    }
    name_close(coid);
}
