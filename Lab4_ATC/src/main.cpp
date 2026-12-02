#include "AirTrafficControl.h"
#include "Radar.h"
int main() {
    AirTrafficControl atc;
    // The input file is read from the directory where this process starts.
    atc.readPlanesFromFile("planes.txt");
    Radar radar;
    // startPlanes waits for every aircraft, including later scheduled arrivals.
    atc.startPlanes();
    // Tell the other processes to stop only after all aircraft have finished.
    radar.finish();
    return 0;
}
