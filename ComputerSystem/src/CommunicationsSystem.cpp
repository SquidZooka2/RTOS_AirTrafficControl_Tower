// ============================================================================
// CommunicationsSystem.cpp - COEN320 Task 4
//
// The "radio" between the ground and the planes.
//   * It listens on its own channel ("abdk_comms") for commands from the
//     Computer System.
//   * For each command it connects to the right plane's channel ("abdk_<id>",
//     the name Aircraft.cpp registers) and sends the command there.
// ============================================================================

#include "CommunicationsSystem.h"
#include "ATCTimer.h"     // [NEW] configureRealTimeThread

#include <atomic>         // std::atomic = a variable that is safe to share between threads
#include <string>
#include <cstring>        // std::memcpy, std::memset
#include <cstdio>         // perror
#include <cerrno>         // errno
#include <cstdint>
#include <time.h>         // CLOCK_MONOTONIC
#include <sys/neutrino.h> // MsgReceive, MsgReply, MsgSend, TimerTimeout
#include <sys/iomsg.h>    // _IO_CONNECT, _IO_BASE, _IO_MAX

// Must be IDENTICAL to COMMS_CHANNEL_NAME in ComputerSystem.cpp.
#define COMMS_CHANNEL_NAME "abdk_comms"

// [NEW] Must be IDENTICAL to DISPLAY_CHANNEL in display.cpp.
#define DISPLAY_CHANNEL_NAME "abdk_display"

// [NEW] notifyDisplay: after a command reached a plane, send the same message to
// the Display so it can show the change right away. If the Display is not
// running we simply skip it.
static void notifyDisplay(const Message_inter_process& out) {
    int display = name_open(DISPLAY_CHANNEL_NAME, 0);
    if (display == -1) return;
    int reply = 0;
    MsgSend(display, &out, sizeof(out), &reply, sizeof(reply));
    name_close(display);
}

// Defined in ComputerSystem.cpp (thread-safe printing).
void printLine(const std::string& text);

// true while the thread should keep running; the destructor sets it to false.
static std::atomic<bool> commsRunning(true);

// ----------------------------------------------------------------------------
// isNamingMessage: QNX sends some internal messages to a named channel (for
// example when another program calls name_open). They are NOT our messages and
// must be answered, otherwise the other program would wait forever.
//   inputs : rcvid = ID of the sender, buf = the bytes we received
//   output : true if it was such an internal message (already answered)
// ----------------------------------------------------------------------------
static bool isNamingMessage(int rcvid, const void* buf) {
    uint16_t type;
    std::memcpy(&type, buf, sizeof(type));            // look at the first 2 bytes
    if (type == _IO_CONNECT) {
        MsgReply(rcvid, EOK, NULL, 0);                // EOK = "OK, no error"
        return true;
    }
    if (type > _IO_BASE && type <= _IO_MAX) {
        MsgError(rcvid, ENOSYS);                      // other internal requests: "not supported"
        return true;
    }
    return false;                                     // a normal message of ours
}

// Constructor: start the thread that listens for commands.
CommunicationsSystem::CommunicationsSystem() {
    commsRunning = true;
    Communications_System = std::thread(&CommunicationsSystem::HandleCommunications, this);
}

// Destructor: tell the thread to stop, then wait for it (takes at most ~0.5 s).
CommunicationsSystem::~CommunicationsSystem() {
    commsRunning = false;
    if (Communications_System.joinable()) {
        Communications_System.join();
    }
}

// ============================================================================
// HandleCommunications: the thread's loop.
//   1. name_attach  -> create a channel other threads can find by name.
//   2. MsgReceive   -> wait for a message.
//   3. messageAircraft -> forward it to the plane.
//   4. MsgReply     -> tell the sender we are done (this un-blocks its MsgSend).
// ============================================================================
void CommunicationsSystem::HandleCommunications() {
    // [NEW] Sporadic task (polled every 0.5 s): lowest RM priority + run on CPU 0
    configureRealTimeThread(PRIO_SPORADIC, "Communications System");

    // name_attach(NULL, name, 0): registers 'name' and creates a channel.
    // Returns a pointer to a structure (attach->chid is the channel ID),
    // or NULL on failure.
    name_attach_t* attach = name_attach(NULL, COMMS_CHANNEL_NAME, 0);
    if (attach == NULL) {
        perror("CommunicationsSystem: name_attach");
        return;
    }
    printLine("Communications System: ready.");

    while (commsRunning) {
        Message msg;
        std::memset(&msg, 0, sizeof(msg));

        // MsgReceive normally waits forever. TimerTimeout, called just before it,
        // makes the NEXT blocking call give up after 0.5 s (nanoseconds below),
        // so we can re-check commsRunning and shut down cleanly.
        uint64_t timeoutNs = 500000000ULL;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeoutNs, NULL);

        // MsgReceive(channelID, buffer, bufferSize, info)
        //   Returns: rcvid > 0 for a message (use it in MsgReply),
        //            0 for a "pulse" (a tiny system notification, no reply allowed),
        //            -1 on error / timeout (errno says which).
        int rcvid = MsgReceive(attach->chid, &msg, sizeof(msg), NULL);

        if (rcvid == -1) {
            if (errno == ETIMEDOUT || errno == EINTR) {
                continue;                 // just the 0.5 s timeout: loop again
            }
            perror("CommunicationsSystem: MsgReceive");
            break;
        }
        if (rcvid == 0) {
            continue;                     // pulse: ignore
        }
        if (isNamingMessage(rcvid, &msg)) {
            continue;                     // internal QNX message, already handled
        }

        // A real command. Forward it BEFORE replying: the sender is still blocked,
        // so the data msg.data points to is guaranteed to still exist.
        messageAircraft(msg);

        int reply = 0;
        // MsgReply(rcvid, status, replyBuffer, replySize): answers the sender.
        MsgReply(rcvid, EOK, &reply, sizeof(reply));
    }

    name_detach(attach, 0);               // remove our channel name
}

// ============================================================================
// messageAircraft: send one command to one plane.
//   input : msg = command from the Computer System (type, planeID, data pointer)
//   output: nothing (success or failure is printed)
// ============================================================================
void CommunicationsSystem::messageAircraft(const Message& msg) {
    // 1. Work out how many payload bytes this command type must carry.
    size_t expectedSize = 0;
    switch (msg.type) {
        case MessageType::REQUEST_CHANGE_OF_HEADING:
        case MessageType::REQUEST_CHANGE_ALTITUDE:
            expectedSize = sizeof(msg_change_heading);    // speed and altitude use this struct
            break;
        case MessageType::REQUEST_CHANGE_POSITION:
            expectedSize = sizeof(msg_change_position);
            break;
        default:
            printLine("Communications System: message type not meant for aircraft, ignored.");
            return;
    }

    // 2. Safety check: never copy from a missing or wrongly sized payload.
    if (msg.data == NULL || msg.dataSize != expectedSize) {
        printLine("Communications System: bad payload, command dropped.");
        return;
    }

    // 3. Build the message for the aircraft. It needs the *bytes* of the payload
    //    inside the message (a pointer would be meaningless in another program).
    Message_inter_process out;
    std::memset(&out, 0, sizeof(out));
    out.header   = true;                     // true: Aircraft.cpp checks this to know it is inter-process
    out.type     = msg.type;
    out.planeID  = msg.planeID;
    out.dataSize = expectedSize;
    std::memcpy(out.data.data(), msg.data, expectedSize);   // copy the payload bytes

    // 4. Find the plane's channel. Aircraft.cpp registers "abdk_" + its ID.
    std::string planeName = "abdk_" + std::to_string(msg.planeID);
    int plane = name_open(planeName.c_str(), 0);
    if (plane == -1) {
        printLine("Communications System: plane " + std::to_string(msg.planeID) +
                  " not found (not in the airspace?).");
        return;
    }

    // 5. Send it. The plane replies after applying the change.
    int reply = 0;
    if (MsgSend(plane, &out, sizeof(out), &reply, sizeof(reply)) == -1) {
        perror("Communications System: MsgSend to aircraft");
    } else {
        printLine("Communications System: command delivered to plane " +
                  std::to_string(msg.planeID) + ".");
        notifyDisplay(out);   // [NEW] show the change on the Display
    }
    name_close(plane);
}
