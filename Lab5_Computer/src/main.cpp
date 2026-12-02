#include "ComputerSystem.h"
#include "OperatorConsole.h"
#include "CommunicationsSystem.h"
int main() {
    ComputerSystem computer;
    // Radar creates the shared memory, so it must be started first.
    if (!computer.startMonitoring()) return 1;
    // Task 4: connect the operator console to aircraft through CommunicationsSystem.
    CommunicationsSystem comms(computer);
    OperatorConsole console;
    // Once monitoring ends, the console and communications threads can stop.
    computer.joinThread();
    return 0;
}
