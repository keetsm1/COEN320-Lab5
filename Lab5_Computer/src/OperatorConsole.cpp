#include "OperatorConsole.h"
#include <sys/neutrino.h>
#include <cstring>
#include <cstdio>

//op constructor creates seperate thread so that wiating for user input does not interrupt radar simulation.
OperatorConsole::OperatorConsole(){
	Operator_Console = std::thread(
			&OperatorConsole::HandleConsoleInputs, this);
}

//destructor waits for console thread to finsh
OperatorConsole::~OperatorConsole(){
	if(Operator_Console.joinable()){
		Operator_Console.join();
	}
}


void OperatorConsole::HandleConsoleInputs() {

    int coid = name_open("gunkeet_computer", 0);

    if (coid == -1) {
        perror("Connection failed");
        return;
    }

    while (!exit) {

        std::string command;
        std::cout << "Enter command: ";
        if (!(std::cin >> command)) break;

        Message_inter_process msg{};
        msg.header = true; //this shows that this is an interprocess meessage

        if (command == "heading") {

            msg_change_heading heading{};

            if (!(std::cin >> heading.ID
                           >> heading.VelocityX
                           >> heading.VelocityY
                           >> heading.VelocityZ)) break;

            msg.type = MessageType::REQUEST_CHANGE_OF_HEADING;
            msg.planeID = heading.ID;
            msg.dataSize = sizeof(heading);

            memcpy(msg.data.data(), &heading, sizeof(heading));

        } else if (command == "exit") {

            msg.type = MessageType::EXIT;
            exit = true;

        } else {
            std::cout << "Invalid command\n";
            continue;
        }

        if (MsgSend(coid, &msg, sizeof(msg), 0, 0) == -1)
            perror("Failed to send command");
        else
            logCommand(command);
    }

    name_close(coid);
}


void OperatorConsole::logCommand(const std::string& command) {
    std::cout << "Command executed: " << command << std::endl;
}
