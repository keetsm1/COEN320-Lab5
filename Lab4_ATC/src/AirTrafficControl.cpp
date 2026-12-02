#include "AirTrafficControl.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

using namespace std;

AirTrafficControl::AirTrafficControl() {
    // Constructor remains empty
}

AirTrafficControl::~AirTrafficControl() {
}

void AirTrafficControl::readPlanesFromFile(const string& fileName) {
    ifstream file(fileName);
    if (!file.is_open()) {
        cerr << "Error opening file: " << fileName << endl;
        return;
    }

    string line;
    while (getline(file, line)) {
        stringstream ss(line);
        PlaneData data;

        ss >> data.arrivaTime >> data.id >> data.posX >> data.posY >> data.posZ
           >> data.speedX >> data.speedY >> data.speedZ;

        if (ss.fail()) {
            cerr << "Error parsing line: " << line << endl;
            continue;  // Skip invalid lines
        }

        // Store the plane data in the vector
        planeData.push_back(data);
    }

    file.close();


}

void AirTrafficControl::startPlanes() {
    // For each plane data, create an Aircraft instance and start its thread
    for (const auto& data : planeData) {
        // Print the values when creating the Aircraft instance (optional)
        cout << "Creating Aircraft " << data.id << ": "
                  << "Pos(" << data.posX << ", " << data.posY << ", " << data.posZ << ") "
                  << "Speed(" << data.speedX << ", " << data.speedY << ", " << data.speedZ << ") "
                  << "ArrivalTime(" << data.arrivaTime << ")\n";

        // Dynamically allocate Aircraft instance and store the pointer in planes vector
        Aircraft* plane = new Aircraft(data.id, data.posX, data.posY, data.posZ,
                                       data.speedX, data.speedY, data.speedZ, data.arrivaTime);
        planes.push_back(plane);  // Store the pointer in the vector
    }

    // Join all aircraft threads
    for (Aircraft* Plane : planes) {
        if (pthread_join(Plane->thread_id, nullptr) != 0) { // join with each plane's thread
            cerr << "Error: pthread_join failed for Aircraft " << Plane->getID() << endl;
            exit(1);
        }
    }
    allPlanesFinished = true;  // Set the flag after all threads are joined
    cout << "All aircraft have finished their tasks and are no longer active.\n";
}

bool AirTrafficControl::areAllPlanesFinished() const {
    return allPlanesFinished;
}

