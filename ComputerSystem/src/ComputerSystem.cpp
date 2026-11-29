// ============================================================================
// ComputerSystem.cpp  -  COEN320 Task 3 (Collision Detection)
//
// WHAT THIS PROGRAM DOES (big picture):
//   1. The Radar program writes all plane positions into "shared memory"
//      (a block of memory that several programs can look at).
//   2. This program opens that same block of memory and READS the planes.
//   3. Every second it checks every pair of planes: "will these two get too
//      close to each other in the next few seconds?"
//   4. If yes, it prints a warning and sends a message to the Display program.
//   [NEW] 5. Every 30 seconds it stores the airspace in a history file.
//   [NEW] 6. It answers the operator's augmented information requests.
// ============================================================================

#include "ComputerSystem.h"
#include "ATCTimer.h"
#include <sys/iomsg.h>    // _IO_CONNECT, _IO_BASE, _IO_MAX (internal QNX message codes)
#include <cstdint>
#include <cmath>          // std::fabs  = absolute value of a decimal number
#include <cstring>        // std::memcpy = copy raw bytes from one place to another
#include <cstdio>         // perror     = print a readable error message
#include <cerrno>         // errno      = a global variable holding the last error code
#include <sstream>        // std::ostringstream = build a text line piece by piece
#include <mutex>          // std::mutex = a lock so two threads don't print at once
#include <stdexcept>      // std::runtime_error = an error we can "throw"
#include <utility>        // std::pair  = a container holding exactly 2 values
#include <sys/dispatch.h> // QNX message passing: name_open, name_close
#include <sys/neutrino.h> // QNX message passing: MsgSend
#include <fstream>        // [NEW] std::ofstream = write the history file
#include <algorithm>      // [NEW] std::max
#include <ctime>          // [NEW] time, ctime

// ----------------------------------------------------------------------------
// Names that must MATCH the other programs exactly
// ----------------------------------------------------------------------------

// Name of the Display program's channel. The Display program must register
// itself with this same text (name_attach), otherwise we can't find it.
#define display_channel_name "abdk_display"

// Name of the shared memory object. Must be IDENTICAL to SHM_NAME in Radar.cpp.
// The leading "/" is required. On QNX it appears as /dev/shmem/abdk_radar_shared_mem
#define SHM_NAME "/abdk_radar_shared_mem"

// Channel where the Operator Console sends its commands (must match OperatorConsole.cpp)
#define COMPUTER_CHANNEL_NAME "abdk_computer"
// Channel of the Communications System (must match CommunicationsSystem.cpp)
#define COMMS_CHANNEL_NAME "abdk_comms"

// [NEW] File where the airspace is stored every 30 seconds
#define HISTORY_FILE "/tmp/abdk_airspace_history.log"

// ----------------------------------------------------------------------------
// Airspace limits (same numbers as in Aircraft.cpp). A plane outside these
// limits has left the airspace, so it can no longer collide with anything.
// ----------------------------------------------------------------------------
static const double AIRSPACE_MIN_X = 0;
static const double AIRSPACE_MAX_X = 100000;
static const double AIRSPACE_MIN_Y = 0;
static const double AIRSPACE_MAX_Y = 100000;
static const double AIRSPACE_MIN_Z = 15000;
static const double AIRSPACE_MAX_Z = 40000;

// ----------------------------------------------------------------------------
// printLine: print one full line of text without it getting mixed with
// another thread's output.
//   input : the text to print
//   output: nothing (it just prints)
// "static" means this function is only visible inside this .cpp file.
// ----------------------------------------------------------------------------
void printLine(const std::string& text) {
    static std::mutex printMutex;                    // one lock shared by all calls
    std::lock_guard<std::mutex> lock(printMutex);    // take the lock (released automatically
                                                     // when we leave this function)
    std::cout << text << std::endl;
}

// isNamingMessage: QNX sends internal messages to a named channel (for example
// when another thread calls name_open). They must be answered or the sender
// would wait forever. Returns true if it was one (already answered).
static bool isNamingMessage(int rcvid, const void* buf) {
    uint16_t type;
    std::memcpy(&type, buf, sizeof(type));   // look at the first 2 bytes
    if (type == _IO_CONNECT) {
        MsgReply(rcvid, EOK, NULL, 0);
        return true;
    }
    if (type > _IO_BASE && type <= _IO_MAX) {
        MsgError(rcvid, ENOSYS);
        return true;
    }
    return false;
}

// ----------------------------------------------------------------------------
// isInsideAirspace: is a position inside the allowed box?
//   input : x, y, z coordinates
//   output: true if inside the box, false if outside
// ----------------------------------------------------------------------------
static bool isInsideAirspace(double x, double y, double z) {
    return x >= AIRSPACE_MIN_X && x <= AIRSPACE_MAX_X &&
           y >= AIRSPACE_MIN_Y && y <= AIRSPACE_MAX_Y &&
           z >= AIRSPACE_MIN_Z && z <= AIRSPACE_MAX_Z;
}

// ----------------------------------------------------------------------------
// readSnapshot: make a safe COPY of the plane list that is in shared memory.
//
// WHY: the Radar program can be writing into shared memory at the exact
// moment we read it, and we might read half-old, half-new data. To avoid
// that, we:
//    1. remember the timestamp (the Radar updates it on every write),
//    2. copy the planes,
//    3. look at the timestamp again.
// If the timestamp is still the same, nobody wrote while we copied, so the
// copy is good. If it changed, we try again (up to 5 times).
//
//   inputs : shm       = pointer to the shared memory
//            timestamp = (output) filled with the time of this snapshot
//            out       = (output) filled with the copied planes
//   output : true if we got a clean copy, false if we gave up
// ----------------------------------------------------------------------------
static bool readSnapshot(const SharedMemory* shm, uint64_t& timestamp,
                         std::vector<msg_plane_info>& out) {
    for (int attempt = 0; attempt < 5; ++attempt) {
        uint64_t t1 = shm->timestamp;      // timestamp BEFORE copying
        int n = shm->count;                // how many planes are stored

        // Safety: never trust the count blindly. The array only holds 100 planes.
        if (n < 0)   n = 0;
        if (n > 100) n = 100;

        // Copy planes [0 .. n-1] from shared memory into our own vector.
        out.assign(shm->plane_data, shm->plane_data + n);

        uint64_t t2 = shm->timestamp;      // timestamp AFTER copying
        if (t1 == t2) {                    // unchanged -> the copy is consistent
            timestamp = t1;
            return true;
        }
    }
    return false;                          // Radar kept changing it; skip this round
}

// ----------------------------------------------------------------------------
// [NEW] radarRunning: the Radar sets 'start' = true while it runs and back to
// false when it shuts down. volatile = always re-read it from shared memory.
// ----------------------------------------------------------------------------
static bool radarRunning(const SharedMemory* shm) {
    return *reinterpret_cast<const volatile bool*>(&shm->start);
}

// ============================================================================
// Constructor / Destructor
// ============================================================================

// Constructor: runs when a ComputerSystem object is created.
// The part after the ":" sets starting values for the member variables:
//   shm_fd = -1       -> "no shared memory file opened yet" (-1 means invalid)
//   shared_mem = null -> "not mapped yet"
//   running = false   -> "monitoring not started"
ComputerSystem::ComputerSystem() : shm_fd(-1), shared_mem(nullptr), running(false) {}

// Destructor: runs when the object is destroyed.
// First stop/wait for the monitoring thread, then release the shared memory.
ComputerSystem::~ComputerSystem() {
    running = false;          // ask the monitoring loop to stop
    listen  = false;          // ask the operator-command thread to stop (it checks every 0.5 s)
    joinThread();             // wait for the monitoring thread
    if (monitorOperatorInput.joinable()) {
        monitorOperatorInput.join();   // wait for the operator-command thread
    }
    if (historyThread.joinable()) {    // [NEW] wait for the history thread (checks every 1 s)
        historyThread.join();
    }
    cleanupSharedMemory();
}

// ============================================================================
// Task 3.2 + 3.3: open and map the shared memory
// ============================================================================
//   output: true  = shared memory is ready to read
//           false = a real error happened (message already printed)
bool ComputerSystem::initializeSharedMemory() {
    int mapFailures = 0;   // counts how many times mmap failed

    while (true) {   // keep trying until it works or we hit a real error

        // ---- Task 3.2: open the shared memory object --------------------------
        // shm_open(name, flags, permissions)
        //   name        : which shared memory object to open
        //   O_RDONLY    : open for READING only (we never write, the Radar does)
        //   0666        : permission bits (only used when creating; ignored here)
        // Returns: a "file descriptor" (a small number that identifies the open
        //          object) on success, or -1 on failure. When it fails, the
        //          global variable errno says why.
        shm_fd = shm_open(SHM_NAME, O_RDONLY, 0666);

        if (shm_fd == -1) {
            if (errno == ENOENT) {
                // ENOENT = "No such file or entry": the Radar hasn't created it yet.
                // That's normal if we started first, so wait 1 second and retry.
                static bool waitingPrinted = false;   // [CHANGED] print the message only once
                if (!waitingPrinted) {
                    std::cout << "Waiting for Radar shared memory...\n";
                    waitingPrinted = true;
                }
                sleep(1);        // sleep(n) pauses this thread for n seconds
                continue;        // go back to the top of the while loop
            }
            // Any other error is a real problem: print it and give up.
            // perror prints our text followed by the system's error description.
            perror("ComputerSystem: shm_open");
            return false;
        }

        // ---- Task 3.3: map it into our memory ---------------------------------
        // mmap makes the shared memory appear as normal memory in our program,
        // so we can read it through a pointer.
        // mmap(address, size, protection, sharing, file descriptor, offset)
        //   NULL          : let the system choose where to place it
        //   sizeof(...)   : how many bytes to map (the size of the SharedMemory struct)
        //   PROT_READ     : we only read it
        //   MAP_SHARED    : share it with other programs (so we see the Radar's changes)
        //   shm_fd        : the object we opened above
        //   0             : start from the beginning
        // Returns: a pointer to the memory, or MAP_FAILED on error.
        void* ptr = mmap(NULL, sizeof(SharedMemory), PROT_READ, MAP_SHARED, shm_fd, 0);

        if (ptr == MAP_FAILED) {
            perror("ComputerSystem: mmap");
            close(shm_fd);     // close the file descriptor we opened
            shm_fd = -1;
            // The Radar may have created the object but not resized it yet,
            // so try a few more times before giving up.
            if (++mapFailures >= 10) {
                return false;
            }
            sleep(1);
            continue;
        }

        // static_cast turns the generic pointer (void*) into a SharedMemory pointer
        shared_mem = static_cast<SharedMemory*>(ptr);
        std::cout << "Shared memory initialized successfully." << std::endl;
        return true;
    }
}

// ============================================================================
// Release the shared memory (called from the destructor)
// ============================================================================
void ComputerSystem::cleanupSharedMemory() {
    // munmap undoes mmap: "I no longer need this memory". It does NOT delete
    // the shared memory object, the Radar owns that.
    if (shared_mem && shared_mem != MAP_FAILED) {
        if (munmap(shared_mem, sizeof(SharedMemory)) == -1) {
            perror("ComputerSystem: munmap");
        }
        shared_mem = nullptr;
    }
    // close undoes shm_open
    if (shm_fd != -1) {
        if (close(shm_fd) == -1) {
            perror("ComputerSystem: close");
        }
        shm_fd = -1;
    }
}

// ============================================================================
// Start the monitoring thread
//   output: true if monitoring started, false if shared memory failed
// ============================================================================
bool ComputerSystem::startMonitoring() {
    if (initializeSharedMemory()) {
        running = true;  // the loop in monitorAirspace keeps going while this is true
        std::cout << "Starting monitoring thread." << std::endl;
        // Create a new thread that runs monitorAirspace() on this object.
        // A thread is a separate "line of execution" that runs at the same
        // time as the rest of the program.
        monitorThread = std::thread(&ComputerSystem::monitorAirspace, this);
        monitorOperatorInput = std::thread(&ComputerSystem::processMessage, this);
        historyThread = std::thread(&ComputerSystem::historyLogger, this);   // [NEW]
        return true;
    } else {
        std::cerr << "Failed to initialize shared memory. Monitoring not started.\n";
        return false;
    }
}

// Wait for the monitoring thread to finish (joinable = it was started and
// hasn't been joined yet).
void ComputerSystem::joinThread() {
    if (monitorThread.joinable()) {
        monitorThread.join();   // blocks until the thread ends
    }
}

// ============================================================================
// The main monitoring loop (runs inside its own thread)
// Every second: read planes from shared memory -> check for collisions.
// ============================================================================
void ComputerSystem::monitorAirspace() {
    // [NEW] Periodic task (period 1 s): RM priority + run on CPU 0.
    // Must be done before creating the timer below.
    configureRealTimeThread(PRIO_PERIOD_1S, "ComputerSystem monitor");

    // A timer that "ticks" every 1 second. timer.waitTimer() pauses until the
    // next tick, so our loop runs once per second.
    ATCTimer timer(1, 0);
    ExecStats stats("ComputerSystem (collision check)");   // [NEW]

    std::vector<msg_plane_info> plane_data_vector;  // our private copy of the planes
    uint64_t timestamp = 0;                         // time of the last snapshot

    // Phase 1: the Radar sets is_empty = true until the first plane enters.
    // Wait here until at least one plane shows up.
    // [CHANGED] We wait for the Radar's 'start' flag instead of is_empty.
    while (running && !radarRunning(shared_mem)) {
        std::cout << "Waiting for planes in airspace...\n";
        timer.waitTimer();
    }

    // Phase 2: check the planes once per second until they have all left.
    while (running) {
        // If the Radar says "no planes", we are done.
        // [CHANGED] We stop only when the Radar has shut down (start == false).
        // An empty airspace between two arrivals no longer stops monitoring.
        if (!radarRunning(shared_mem)) {
            std::cout << "Radar has shut down. Stopping monitoring.\n";   // [CHANGED] message
            running = false;
            break;   // leave the loop
        }

        timer.tick();   // [NEW] start of the measured work

        // Get a clean copy of the plane data (see readSnapshot above).
        plane_data_vector.clear();
        if (!readSnapshot(shared_mem, timestamp, plane_data_vector)) {
            std::cerr << "Shared memory changed during read, retrying next cycle\n";
            timer.waitTimer();
            continue;   // skip the rest of this loop round and start the next one
        }

        // A collision needs at least 2 planes.
        if (plane_data_vector.size() > 1) {
            checkCollision(timestamp, plane_data_vector);
        } else {
            std::cout << "No collision possible with single plane\n";
        }

        stats.add(timer.tock());   // [NEW] end of the measured work

        timer.waitTimer();   // wait for the next 1 second tick
    }

    std::cout << "Exiting monitoring loop." << std::endl;
    printLine(stats.report());   // [NEW] best / worst / average execution time
}


// ============================================================================
// Send the collision message to the Display process using QNX message passing
//   input : msg = the message to send
//   output: nothing. Throws std::runtime_error if the Display can't be found.
// ============================================================================
void ComputerSystem::sendCollisionToDisplay(const Message_inter_process& msg) {

    // name_open(name, flags)
    //   name  : the channel name the Display registered
    //   flags : 0 = look only on this computer
    // Returns: a connection ID (a number used for sending), or -1 on failure.
    int display_channel = name_open(display_channel_name, 0);
    if (display_channel == -1) {
        throw std::runtime_error("Computer system: Error occurred while attaching to display");
    }

    int reply = 0;   // the Display's answer will be stored here

    // MsgSend(connection, send_buffer, send_size, reply_buffer, reply_size)
    // It BLOCKS (waits) until the Display calls MsgReply.
    // Returns -1 on error.
    int status = MsgSend(display_channel, &msg, sizeof(msg), &reply, sizeof(reply));
    if (status == -1) {
        perror("Computer system: Error occurred while sending message to display channel");
    }

    // Disconnect, otherwise every alert would leave a connection open.
    name_close(display_channel);
}


// ============================================================================
// Task 3.4 + 3.5: check every pair of planes and report collisions
//   inputs : currentTime = timestamp of this snapshot (for the printout)
//            planes      = the list of planes to check
// ============================================================================
void ComputerSystem::checkCollision(uint64_t currentTime, std::vector<msg_plane_info> planes) {
    std::cout << "Checking for collisions at time: " << currentTime << std::endl;

    // [NEW] Look-ahead actually used (same value as in checkAxes)
    const int horizon = timeConstraintCollisionFreq.load();   // n is used directly

    // Each entry is one pair (planeA_ID, planeB_ID) predicted to collide.
    std::vector<std::pair<int, int>> collisionPairs;

    // Compare every plane i with every plane j that comes AFTER it.
    // Starting j at i+1 means each pair is checked once (not A-B and B-A)
    // and a plane is never compared with itself.
    for (size_t i = 0; i < planes.size(); ++i) {
        for (size_t j = i + 1; j < planes.size(); ++j) {

            if (checkAxes(planes[i], planes[j])) {
                // Remember this pair so we can send it to the Display.
                collisionPairs.emplace_back(planes[i].id, planes[j].id);

                // Task: print a warning on the console.
                std::ostringstream os;   // like cout, but builds a string
                os << "WARNING: predicted collision between plane " << planes[i].id   // [CHANGED] \a = terminal bell (alarm)
                   << " and plane " << planes[j].id
                   << " within " << horizon << " s";   // [CHANGED] actual look-ahead
                printLine(os.str());
            }
        }
    }

    // No collisions found: nothing to send.
    if (collisionPairs.empty()) {
        return;
    }

    // The message has a fixed 256-byte data area. Work out how many pairs fit
    // (sizeof = number of bytes one item takes in memory).
    const size_t maxPairs = 256 / sizeof(std::pair<int, int>);
    if (collisionPairs.size() > maxPairs) {
        collisionPairs.resize(maxPairs);   // drop the extra pairs
    }

    // ---- Build the message for the Display process (Task 3.5) ---------------
    // The {} sets every byte to 0 first so nothing contains random leftovers.
    Message_inter_process msg_to_send{};
    msg_to_send.header   = true;                              // true = inter-process message
    msg_to_send.planeID  = -1;                                // not about one single plane
    msg_to_send.type     = MessageType::COLLISION_DETECTED;   // tells Display what this is
    msg_to_send.dataSize = collisionPairs.size() * sizeof(std::pair<int, int>); // bytes used

    // memcpy(destination, source, number_of_bytes) copies raw bytes.
    // Here it copies the list of pairs into the message's data area.
    std::memcpy(msg_to_send.data.data(), collisionPairs.data(), msg_to_send.dataSize);

    // Send it. sendCollisionToDisplay throws an error if the Display isn't
    // running; "try/catch" lets us handle that without crashing.
    try {
        sendCollisionToDisplay(msg_to_send);
    } catch (const std::exception& e) {
        std::cerr << e.what() << " (is the Display process running?)\n";
    }
}

// ============================================================================
// Task 3.4: will plane1 and plane2 get too close to each other?
//
// Method: look into the future one second at a time. Each plane moves by its
// speed every second, so after t seconds:
//        position(t) = position now + speed * t
// For each t we compare the two planes. They "collide" when they are closer
// than the limits on ALL THREE axes at the same time:
//        |dx| < CONSTRAINT_X  and  |dy| < CONSTRAINT_Y  and  |dz| < CONSTRAINT_Z
//
//   inputs : the two planes (position + velocity)
//   output : true = predicted collision, false = no collision
// ============================================================================
bool ComputerSystem::checkAxes(msg_plane_info plane1, msg_plane_info plane2) {
    // [NEW] Always look at least 3 minutes ahead (alarm requirement). If the
    // operator sets n larger than that, look n seconds ahead instead.
    // [NEW] Look n seconds ahead. The default n = 180 s gives the required
    // 3-minute alarm; the operator can change n at runtime ("time <n>").
    const int horizon = timeConstraintCollisionFreq.load();

    for (int t = 0; t <= horizon; ++t) {   // [CHANGED] was timeConstraintCollisionFreq

        // Where will each plane be after t seconds?
        double x1 = plane1.PositionX + plane1.VelocityX * t;
        double y1 = plane1.PositionY + plane1.VelocityY * t;
        double z1 = plane1.PositionZ + plane1.VelocityZ * t;

        double x2 = plane2.PositionX + plane2.VelocityX * t;
        double y2 = plane2.PositionY + plane2.VelocityY * t;
        double z2 = plane2.PositionZ + plane2.VelocityZ * t;

        // If either plane has left the airspace by now, it is gone and cannot
        // collide any more. Planes move in straight lines, so they never come
        // back, so we can stop looking.
        if (!isInsideAirspace(x1, y1, z1) || !isInsideAirspace(x2, y2, z2)) {
            return false;
        }

        // Distance between the planes on each axis. fabs makes it positive
        // (e.g. -5 becomes 5) because we only care HOW FAR apart they are.
        double dx = std::fabs(x1 - x2);
        double dy = std::fabs(y1 - y2);
        double dz = std::fabs(z1 - z2);

        // Close enough on all three axes at the same moment -> collision.
        if (dx < CONSTRAINT_X && dy < CONSTRAINT_Y && dz < CONSTRAINT_Z) {
            return true;
        }
    }
    return false;   // checked the whole look-ahead window, never too close
}

// ============================================================================
// Send the collision message to the Display process using QNX message passing
//   input : msg = the message to send
//   output: nothing. Throws std::runtime_error if the Display can't be found.
//
// HOW QNX MESSAGE PASSING WORKS:
//   * A "server" program (Display) creates a named channel (name_attach)
//     and waits for messages (MsgReceive).
//   * A "client" program (us) connects by name (name_open), then sends a
//     message with MsgSend. MsgSend WAITS until the server replies.
//   * When finished, the client disconnects with name_close.
// ============================================================================
// ============================================================================
// processMessage: runs in its own thread. Listens for commands from the
// Operator Console and passes them on.
// ============================================================================
void ComputerSystem::processMessage() {
    // [NEW] Sporadic task (polled every 0.5 s): lowest RM priority + run on CPU 0
    configureRealTimeThread(PRIO_SPORADIC, "ComputerSystem command listener");

    // Create a named channel the console can connect to (see sendToComputerSystem).
    name_attach_t* attach = name_attach(NULL, COMPUTER_CHANNEL_NAME, 0);
    if (attach == NULL) {
        perror("ComputerSystem: name_attach (operator channel)");
        return;
    }
    printLine("Computer System: listening for operator commands.");

    while (listen) {
        Message msg;
        std::memset(&msg, 0, sizeof(msg));

        // Make the next MsgReceive give up after 0.5 s (500,000,000 ns) so the
        // loop can re-check "listen" and shut down cleanly.
        uint64_t timeoutNs = 500000000ULL;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeoutNs, NULL);

        // Returns: > 0 = a message (rcvid is needed to reply), 0 = a pulse
        // (system notification, cannot be replied to), -1 = error or timeout.
        int rcvid = MsgReceive(attach->chid, &msg, sizeof(msg), NULL);

        if (rcvid == -1) {
            if (errno == ETIMEDOUT || errno == EINTR) {
                continue;                     // just the timeout: loop again
            }
            perror("ComputerSystem: MsgReceive (operator channel)");
            break;
        }
        if (rcvid == 0) continue;             // pulse: ignore
        if (isNamingMessage(rcvid, &msg)) continue;

        // The sender is blocked in MsgSend until we reply, so msg.data stays valid here.
        int reply = 0;                        // 0 = accepted, -1 = unknown command
        switch (msg.type) {
            case MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS:
                handleTimeConstraintChange(msg);   // handled here, by us
                break;

            case MessageType::REQUEST_AUGMENTED_INFO:   // [NEW] FL, speed, position -> Display
                reply = handleAugmentedInfoRequest(msg) ? 0 : -1;
                break;

            case MessageType::REQUEST_CHANGE_OF_HEADING:
            case MessageType::REQUEST_CHANGE_POSITION:
            case MessageType::REQUEST_CHANGE_ALTITUDE:
                sendMessagesToComms(msg);          // aircraft commands go to the Communications System
                break;

            default:
                reply = -1;
                break;
        }

        MsgReply(rcvid, EOK, &reply, sizeof(reply));   // un-block the console
    }

    name_detach(attach, 0);   // remove the channel name
}

// ============================================================================
// sendMessagesToComms: forward an aircraft command to the Communications System.
//   input : msg = the command (same Message we received)
// ============================================================================
void ComputerSystem::sendMessagesToComms(const Message& msg) {
    int comms = name_open(COMMS_CHANNEL_NAME, 0);    // connect by name; -1 on failure
    if (comms == -1) {
        printLine("Computer System: Communications System not found.");
        return;
    }

    int reply = -1;
    if (MsgSend(comms, &msg, sizeof(msg), &reply, sizeof(reply)) == -1) {
        perror("ComputerSystem: MsgSend to Communications System");
    }
    name_close(comms);
}

// ============================================================================
// handleTimeConstraintChange: change how many seconds ahead we look for collisions.
//   input : msg = message whose data points to an int (the new number of seconds)
// ============================================================================
void ComputerSystem::handleTimeConstraintChange(const Message& msg) {
    // Safety check: the message must carry exactly one int.
    // sizeof(int) = how many bytes an int takes (4 on this system).
    if (msg.data == NULL || msg.dataSize != sizeof(int)) {
        printLine("Computer System: bad time-constraint message, ignored.");
        return;   // leave the function without changing anything
    }

    // msg.data is a generic pointer (void*), so we can't read a number through
    // it directly. memcpy(destination, source, number_of_bytes) copies the raw
    // bytes into our own int variable.
    int newValue = 0;
    std::memcpy(&newValue, msg.data, sizeof(int));

    // Reject silly values (zero, negative, or absurdly large).
    if (newValue < 1 || newValue > 3600) {
        printLine("Computer System: time constraint must be between 1 and 3600 seconds.");
        return;
    }

    // Store the new value. checkAxes reads this variable, so the next
    // collision check (within 1 second) uses the new look-ahead time.
    timeConstraintCollisionFreq = newValue;
    printLine("Computer System: collision look-ahead time is now " +
              std::to_string(newValue) + " s.");
}

// ============================================================================
// [NEW] historyLogger: periodic task (period 30 s), runs in its own thread.
// Appends the whole airspace to HISTORY_FILE so the history of the airspace
// can be reconstructed afterwards. It wakes up every second (so it stops
// quickly at shutdown) but only writes every 30th second.
// ============================================================================
void ComputerSystem::historyLogger() {
    configureRealTimeThread(PRIO_PERIOD_30S, "ComputerSystem history");
    ATCTimer timer(1, 0);
    ExecStats stats("ComputerSystem (history write)");

    // Mark the start of a new run in the file
    {
        std::ofstream f(HISTORY_FILE, std::ios::app);
        if (f.is_open()) {
            time_t now = time(NULL);
            f << "\n===== New simulation run: " << ctime(&now);   // ctime ends with '\n'
        } else {
            printLine("Computer System: cannot open " HISTORY_FILE);
        }
    }

    std::vector<msg_plane_info> planes;
    uint64_t timestamp = 0;
    int secondsSinceWrite = HISTORY_PERIOD_SECONDS;   // first record as soon as the Radar runs

    while (running) {
        timer.waitTimer();
        if (!running || !radarRunning(shared_mem)) continue;   // stopped, or Radar not started yet
        if (++secondsSinceWrite < HISTORY_PERIOD_SECONDS) continue;
        secondsSinceWrite = 0;

        timer.tick();
        if (readSnapshot(shared_mem, timestamp, planes)) {
            writeHistory(timestamp, planes);
        }
        stats.add(timer.tock());
    }

    printLine(stats.report());
}

// [NEW] One history record: radar time, then one line per aircraft
void ComputerSystem::writeHistory(uint64_t radarTime, const std::vector<msg_plane_info>& planes) {
    std::ofstream f(HISTORY_FILE, std::ios::app);
    if (!f.is_open()) return;

    f << "[radar time " << radarTime << " s] " << planes.size()
      << " aircraft, look-ahead n = " << timeConstraintCollisionFreq.load() << " s\n";
    for (const auto& p : planes) {
        f << "  id=" << p.id
          << " pos=(" << p.PositionX << ", " << p.PositionY << ", " << p.PositionZ << ")"
          << " vel=(" << p.VelocityX << ", " << p.VelocityY << ", " << p.VelocityZ << ")"
          << " FL" << static_cast<int>(p.PositionZ / 100) << "\n";
    }
}

// ============================================================================
// [NEW] handleAugmentedInfoRequest: the operator asked for the flight level,
// speed and position of one aircraft. Find it in the latest radar scan and
// send it to the Display (type REQUEST_AUGMENTED_INFO, data = msg_plane_info).
//   output: true if the plane was found, false otherwise
// ============================================================================
bool ComputerSystem::handleAugmentedInfoRequest(const Message& msg) {
    std::vector<msg_plane_info> planes;
    uint64_t timestamp = 0;
    if (shared_mem == nullptr || !readSnapshot(shared_mem, timestamp, planes)) {
        printLine("Computer System: radar data unavailable, try again.");
        return false;
    }

    for (const auto& p : planes) {
        if (p.id != msg.planeID) continue;

        std::ostringstream os;
        os << "Computer System: augmented info for plane " << p.id
           << " -> FL" << static_cast<int>(p.PositionZ / 100)
           << ", speed (" << p.VelocityX << ", " << p.VelocityY << ", " << p.VelocityZ << ")"
           << ", position (" << p.PositionX << ", " << p.PositionY << ", " << p.PositionZ << ")";
        printLine(os.str());

        Message_inter_process out;
        std::memset(&out, 0, sizeof(out));
        out.header   = true;
        out.type     = MessageType::REQUEST_AUGMENTED_INFO;
        out.planeID  = p.id;
        out.dataSize = sizeof(msg_plane_info);
        std::memcpy(out.data.data(), &p, sizeof(msg_plane_info));

        // Same QNX send as for collisions (the function name is historical)
        try {
            sendCollisionToDisplay(out);
        } catch (const std::exception& e) {
            std::cerr << e.what() << " (is the Display process running?)\n";
        }
        return true;
    }

    printLine("Computer System: plane " + std::to_string(msg.planeID) +
              " is not in the airspace.");
    return false;
}
