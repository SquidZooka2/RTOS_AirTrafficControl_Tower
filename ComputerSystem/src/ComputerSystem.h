// Coen320 Task: Read this file and make the ComputerSystem.cpp file with the
// implementation of the functions declared in this header file
#ifndef COMPUTER_SYSTEM_H
#define COMPUTER_SYSTEM_H

#include <iostream>
#include <thread>
#include <atomic>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <chrono>
#include <vector>
#include <string>   // [NEW]

const double CONSTRAINT_X = 3000; // width of plane
const double CONSTRAINT_Y = 3000; // length
const double CONSTRAINT_Z = 1000; // height

// [NEW] An alarm must be raised for a violation now or within 3 minutes,
// whatever look-ahead value n the operator sets.
const int ALARM_HORIZON_SECONDS = 180;
// [NEW] The airspace is stored in the history file every 30 seconds
const int HISTORY_PERIOD_SECONDS = 30;

#include "Msg_structs.h"  // Include the structure definition for msg_plane_info

class ComputerSystem {
public:
    ComputerSystem();
    ~ComputerSystem();

    bool startMonitoring();
    void joinThread();

private:
    void monitorAirspace();
    bool initializeSharedMemory();
    void cleanupSharedMemory();

    //Collsion detection
    void checkCollision(uint64_t currentTime, std::vector<msg_plane_info> planes);
    bool checkAxes(msg_plane_info plane1, msg_plane_info plane2);
    bool sameSpeed(double peed1, double speed2);

    //Handle messages from operator
    void processMessage();
    void sendMessagesToComms(const Message& msg);
    void handleTimeConstraintChange(const Message& msg);
    void sendCollisionToDisplay(const Message_inter_process& msg);

    // [NEW] Airspace history (periodic task, 30 s)
    void historyLogger();
    void writeHistory(uint64_t radarTime, const std::vector<msg_plane_info>& planes);

    // [NEW] Augmented information request from the operator
    bool handleAugmentedInfoRequest(const Message& msg);

    // [CHANGED] atomic: written by the operator thread, read by the monitor thread
    std::atomic<int> timeConstraintCollisionFreq{180};



    int shm_fd;
    SharedMemory* shared_mem;
    std::thread monitorThread;
    std::thread monitorOperatorInput;
    std::thread historyThread;   // [NEW]
    std::atomic<bool> running;

    bool listen = true;
};

#endif // COMPUTER_SYSTEM_H
