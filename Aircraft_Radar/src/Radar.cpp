#include "Radar.h"
#include <sys/dispatch.h>
#include <cstdio>


#define RADAR_CHANNEL_NAME "abdk_Radar"
#define SHM_NAME "/abdk_radar_shared_mem"

Radar::Radar(uint64_t& tick_counter) : tick_counter_ref(tick_counter), activeBufferIndex(0), timer(1,0), stopThreads(false) {
    clearSharedMemory();

    Radar_channel = name_attach(NULL, "abdk_Radar", 0);
    if (Radar_channel == NULL) {
        std::cerr << "Failed to create channel for Radar" << std::endl;
        exit(EXIT_FAILURE);
    }

    Arrival_Departure = std::thread(&Radar::ListenAirspaceArrivalAndDeparture, this);
    UpdatePosition = std::thread(&Radar::ListenUpdatePosition, this);
}

Radar::~Radar() {
    // Join threads to ensure proper cleanup
    shutdown();
    clearSharedMemory();//For future Use */
    if (shm_unlink(SHM_NAME) == -1 && errno != ENOENT){
    	perror("Radar: shm_unlink");
    }
}

void Radar::shutdown() {
    // Set stop flag and wait for threads to complete
    stopThreads.store(true);

    // If the channel exists, close it properly
    if (Radar_channel) {
        name_detach(Radar_channel, 0);
    }

    if (Arrival_Departure.joinable()) {
        Arrival_Departure.join();
    }
    if (UpdatePosition.joinable()) {
        UpdatePosition.join();
    }
}


// Method to get the current active buffer
std::vector<msg_plane_info>& Radar::getActiveBuffer() {
    return planesInAirspaceData[activeBufferIndex];
}
//Coen320_Lab (Task0): Create channel to be reachable by radar that wants to poll the Airplane
//Radar Channel name should contain your group name
//To choose the channel with concatenating your group name with "Radar"
//Note: It is critical to not interfere with other groups
void Radar::ListenAirspaceArrivalAndDeparture() {
	// [NEW] Sporadic task (arrivals/departures): lowest RM priority + run on CPU 0
	configureRealTimeThread(PRIO_SPORADIC, "Radar arrival/departure listener");

	if (Radar_channel == NULL) {
		std::cerr << "Failed to create channel for Radar" << std::endl;
		exit(EXIT_FAILURE);
	}
	// Simulated listening for aircraft arrivals and departures
    while (!stopThreads.load()) {
        // Replace with IPC
        Message msg;
        int rcvid = MsgReceive(Radar_channel->chid, &msg, sizeof(msg), nullptr); // Replace with actual channel ID
        if (rcvid == -1) {
        	// Silently skip if MsgReceive fails, but no crash happens
        	// std::cerr << "Error receiving airspace message:" << strerror(errno) << std::endl;
        	continue;
        }

        // Reply back to the client
        int msg_ret = msg.planeID;
        MsgReply(rcvid, 0, &msg_ret, sizeof(msg_ret)); // Send plane's ID back to airplane

        switch (msg.type) {
        case MessageType::ENTER_AIRSPACE:
            addPlaneToAirspace(msg);
            break;
        case MessageType::EXIT_AIRSPACE:
            removePlaneFromAirspace(msg.planeID);
            break;
        default:
        	//All other messages dropped
            //std::cerr << "Unknown airspace message type" << std::endl;
        	break;
        }

    }
}

void Radar::ListenUpdatePosition() {
    // [NEW] Periodic task (period 1 s): RM priority + run on CPU 0
    configureRealTimeThread(PRIO_PERIOD_1S, "Radar poller");
    ExecStats stats("Radar (poll airspace + write shared memory)");   // [NEW]

    while (!stopThreads.load()) {
    	timer.waitTimer(); // Wait for the next timer interval before polling again
    	timer.tick();      // [NEW] start of the measured work
    	// Only poll airspace if there are planes
        if (!planesInAirspace.empty()) {
            pollAirspace();  // Call pollAirspace() to gather position data
            writeToSharedMemory();  // Write active buffer to shared memory //For future Use
            wasAirspaceEmpty = false;
        } else if (!wasAirspaceEmpty){
        	// Only write empty buffer once after transition to empty
        	writeToSharedMemory();  // Write to shared mem when all planes have left the airspace //For future Use
        	wasAirspaceEmpty = true;  // Set flag to indicate airspace is empty
        } else{
        	//std::cout << "Airspace is empty\n";
        }
        stats.add(timer.tock());   // [NEW] end of the measured work

    }
    logLine(stats.report());   // [NEW] best / worst / average execution time
}

void Radar::pollAirspace(){

	airspaceMutex.lock();
	// Make a copy of the current planes in airspace to avoid modification during iteration
	std::unordered_set<int> planesToPoll = planesInAirspace;
	airspaceMutex.unlock();

	int inactiveBufferIndex = (activeBufferIndex + 1) % 2;
	std::vector<msg_plane_info>& inactiveBuffer = planesInAirspaceData[inactiveBufferIndex];
	inactiveBuffer.clear();


	//make channel to aircraft
	for (int planeID: planesToPoll){

		airspaceMutex.lock();
		bool isPlaneInAirspace = planesInAirspace.find(planeID) != planesInAirspace.end();
		airspaceMutex.unlock();
		if (isPlaneInAirspace){
			try {
			// Confirm that the plane is still in airspace
				msg_plane_info plane_info = getAircraftData(planeID);
				inactiveBuffer.emplace_back(plane_info);
			} catch (const std::exception& e) {
				// if error to process plane get next id and exception description
				//std::cerr << "Radar: Failed to get plane data " << planeID << ": " << e.what() << "\n";
				continue;
			}
		}
	}

	// [CHANGED] Buffer switch moved out of the for loop: swap ONCE, after the
	// whole scan is complete (it used to swap after every plane).
	{
		std::lock_guard<std::mutex> lock(bufferSwitchMutex);
	    activeBufferIndex = inactiveBufferIndex;
	}
}

msg_plane_info Radar::getAircraftData(int id) {
    std::string id_str = "abdk_" + std::to_string(id);  // underscore added
    const char* ID = id_str.c_str();
    int plane_channel = name_open(ID, 0);

    if (plane_channel == -1) {
        throw std::runtime_error("Radar: Error occurred while attaching to channel");
    }

    // Request message
    Message requestMsg;
    std::memset(&requestMsg, 0, sizeof(requestMsg));   // [NEW] zero padding bytes: the aircraft inspects the first two bytes
    requestMsg.header = false;
    requestMsg.type = MessageType::REQUEST_POSITION;
    requestMsg.planeID = id;
    requestMsg.data = NULL;
    requestMsg.dataSize = 0;

    // The plane replies with the msg_plane_info struct directly
    msg_plane_info received_info;

    if (MsgSend(plane_channel, &requestMsg, sizeof(requestMsg), &received_info, sizeof(received_info)) == -1) {
        name_close(plane_channel);
        throw std::runtime_error("Radar: Error occurred while sending request message to aircraft");
    }

    name_close(plane_channel);
    return received_info;
}

void Radar::addPlaneToAirspace(Message msg) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	int plane_data = msg.planeID;
    planesInAirspace.insert(plane_data);
    logLine("Plane " + std::to_string(msg.planeID) + " added to airspace");
}

void Radar::removePlaneFromAirspace(int planeID) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	planesInAirspace.erase(planeID);  // Directly remove the integer from the list
	logLine("Plane " + std::to_string(planeID) + " removed from airspace");
}

// Open (or create) the shared memory object and map it into our address space
bool Radar::mapSharedMemory() {
    shm_fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (shm_fd == -1) {
        perror("Radar: shm_open");
        return false;
    }

    // Size the object (needed the first time it is created)
    if (ftruncate(shm_fd, SHARED_MEMORY_SIZE) == -1) {
        perror("Radar: ftruncate");
        close(shm_fd);
        shm_fd = -1;
        return false;
    }

    void* ptr = mmap(NULL, SHARED_MEMORY_SIZE, PROT_READ | PROT_WRITE,
                     MAP_SHARED, shm_fd, 0);
    if (ptr == MAP_FAILED) {
        perror("Radar: mmap");
        close(shm_fd);
        shm_fd = -1;
        sharedMemPtr = nullptr;
        return false;
    }

    sharedMemPtr = static_cast<SharedMemory*>(ptr);
    return true;
}

// Unmap and close, checking each return value
void Radar::unmapSharedMemory() {
    if (sharedMemPtr != nullptr) {
        if (munmap(sharedMemPtr, SHARED_MEMORY_SIZE) == -1) {
            perror("Radar: munmap");
        }
        sharedMemPtr = nullptr;
    }
    if (shm_fd != -1) {
        if (close(shm_fd) == -1) {
            perror("Radar: close(shm_fd)");
        }
        shm_fd = -1;
    }
}
// Task 2.1: copy the latest radar scan into shared memory
void Radar::writeToSharedMemory() {
    if (!mapSharedMemory()) {
        return;   // error already reported by perror
    }

    {
        // Protect the buffer switch while we read and clear the active buffer
        std::lock_guard<std::mutex> lock(bufferSwitchMutex);

        std::vector<msg_plane_info>& activeBuffer = getActiveBuffer();

        sharedMemPtr->timestamp = tick_counter_ref;

        // [NEW] start = true while the Radar is running. clearSharedMemory() (called
        // by the destructor) sets it back to false, which tells the Computer System
        // and the Display that the simulation is over. An empty airspace between two
        // arrivals therefore no longer stops them.
        sharedMemPtr->start = true;

        if (activeBuffer.empty()) {
            // No planes in the latest scan
            sharedMemPtr->count = 0;
            sharedMemPtr->is_empty.store(true);
        } else {
            // plane_data holds at most 100 planes
            size_t n = activeBuffer.size();
            if (n > 100) n = 100;

            std::memcpy(sharedMemPtr->plane_data, activeBuffer.data(),
                        n * sizeof(msg_plane_info));
            sharedMemPtr->count = static_cast<int>(n);
            sharedMemPtr->is_empty.store(false);

            activeBuffer.clear();   // consumed, ready for the next scan
        }
    }

    // Clean up the mapping. The shared memory object itself stays alive
    // so that readers (e.g. the display) can still open it.
    unmapSharedMemory();
}

// Task 2.2: reset shared memory to an empty state

void Radar::clearSharedMemory() {
	// COEN320 Lab4_5 Task 2.2
	// You need to implement the shared memory clearing process here
	// Initialize the shared memory structure to an empty state
	// You need to clear plane_data, count, etc.
	// e.g.
	//std::memset(sharedMemPtr->plane_data, 0, sizeof(sharedMemPtr->plane_data));  // Clear plane data
	//sharedMemPtr->count = 0;  // No planes initially
	//sharedMemPtr->is_empty.store(true);  // Set the is_empty flag to false to not block reader
	// Finally unmap the shared memory and close the file descriptor
	if (!mapSharedMemory()) {
	        return;
	    }

	    std::memset(sharedMemPtr->plane_data, 0, sizeof(sharedMemPtr->plane_data));
	    sharedMemPtr->count = 0;
	    sharedMemPtr->is_empty.store(true);   // tells readers there is nothing to read
	    sharedMemPtr->start = false;
	    sharedMemPtr->timestamp = 0;

	    unmapSharedMemory();
	
}
