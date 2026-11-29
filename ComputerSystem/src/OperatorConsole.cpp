// ============================================================================
// OperatorConsole.cpp - COEN320 Task 4
//
// Lets a human type commands while the simulation runs:
//     speed    <planeID> <vx> <vy> <vz>   change a plane's velocity
//     position <planeID> <x> <y> <z>      move a plane to a new position
//     altitude <planeID> <z>              change a plane's altitude
//     info     <planeID>                  [NEW] show FL, speed and position on the Display
//     time     <seconds>                  change the collision look-ahead time
//     help                                show this list
//     exit                                close the console
// Each command becomes a Message that is sent (QNX IPC) to the Computer System.
// ============================================================================

#include "OperatorConsole.h"
#include "ATCTimer.h"     // [NEW] configureRealTimeThread

#include <string>
#include <sstream>        // std::istringstream = split a line of text into words/numbers
#include <fstream>        // std::ofstream     = write to a file
#include <cstring>        // std::memset       = fill memory with a value
#include <cstdio>         // perror            = print a readable system error
#include <ctime>          // [NEW] time, strftime = timestamp of each logged command
#include <unistd.h>       // STDIN_FILENO      = the number that identifies the keyboard input
#include <sys/select.h>   // select            = wait for keyboard input, with a time limit
#include <sys/time.h>     // struct timeval    = a time duration
#include <sys/neutrino.h> // MsgSend

// Must be IDENTICAL to COMPUTER_CHANNEL_NAME in ComputerSystem.cpp.
#define COMPUTER_CHANNEL_NAME "abdk_computer"

// printLine is defined in ComputerSystem.cpp. This line only tells the compiler
// "it exists somewhere else", so we can print without lines mixing together.
void printLine(const std::string& text);

// ----------------------------------------------------------------------------
// printHelp: show the list of commands.
// ----------------------------------------------------------------------------
static void printHelp() {
    printLine("---------------- Operator commands ----------------\n"
              "  speed    <id> <vx> <vy> <vz>   e.g. speed 3 100 -500 -750\n"
              "  position <id> <x> <y> <z>      e.g. position 2 75000 75000 35000\n"
              "  altitude <id> <z>              e.g. altitude 1 39000\n"
              "  info     <id>                  e.g. info 1   (FL, speed, position)\n"   // [NEW]
              "  time     <seconds>             e.g. time 60\n"
              "  help                           show this list\n"
              "  exit                           close the console\n"
              "---------------------------------------------------");
}

// ----------------------------------------------------------------------------
// sendToComputerSystem: deliver one Message to the Computer System.
//   input : msg = the message to send
//   output: true if the Computer System received it, false otherwise
//
// HOW IT WORKS (QNX message passing):
//   1. name_open("name", 0)  -> connects to a channel that another thread/program
//      registered under that name. Returns a connection ID, or -1 if no such
//      channel exists.
//   2. MsgSend(connection, sendBuffer, sendSize, replyBuffer, replySize)
//      -> sends the bytes and WAITS until the receiver calls MsgReply.
//         Returns -1 on error.
//   3. name_close(connection) -> disconnect.
// ----------------------------------------------------------------------------
static bool sendToComputerSystem(const Message& msg) {
    int connection = name_open(COMPUTER_CHANNEL_NAME, 0);   // 0 = look on this computer only
    if (connection == -1) {
        printLine("Operator: Computer System is not ready (channel not found).");
        return false;
    }

    int reply = -1;   // the Computer System writes its answer here (0 = accepted)
    int status = MsgSend(connection, &msg, sizeof(msg), &reply, sizeof(reply));
    name_close(connection);   // always disconnect, even if the send failed

    if (status == -1) {
        perror("Operator: MsgSend to Computer System");
        return false;
    }
    return reply == 0;
}

// ============================================================================
// Constructor: create the object and start the keyboard-reading thread.
// A thread is a separate line of execution running at the same time as main().
// ============================================================================
OperatorConsole::OperatorConsole() {
    Operator_Console = std::thread(&OperatorConsole::HandleConsoleInputs, this);
}

// Destructor: ask the thread to stop, then wait for it to finish.
OperatorConsole::~OperatorConsole() {
    exit = true;                       // the loop below checks this flag
    if (Operator_Console.joinable()) {
        Operator_Console.join();       // wait until the thread has really ended
    }
}

// ============================================================================
// logCommand: record a command that the operator typed.
//   input : the text of the command
//   output: nothing (prints it and appends it to operator_commands.log)
// ============================================================================
void OperatorConsole::logCommand(const std::string& command) {
    printLine("[OPERATOR] " + command);

    // std::ios::app = "append": add to the end of the file instead of erasing it.
    std::ofstream logFile("operator_commands.log", std::ios::app);
    if (logFile.is_open()) {
        // [CHANGED] each line starts with the wall-clock time of the command
        time_t now = time(NULL);
        char stamp[32];
        strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", localtime(&now));
        logFile << stamp << " | " << command << "\n";
    }
    // If the file can't be opened we silently skip it; logging is optional.
}

// ============================================================================
// HandleConsoleInputs: the thread's main loop.
// Repeat: wait for a line -> split it -> build a Message -> send it.
// ============================================================================
void OperatorConsole::HandleConsoleInputs() {
    // [NEW] Sporadic task (polled every 0.5 s): lowest RM priority + run on CPU 0
    configureRealTimeThread(PRIO_SPORADIC, "Operator console");

    printHelp();

    while (!exit) {
        // ---- Wait up to 0.5 s for the operator to type something --------------
        // Why not just call getline right away? getline waits FOREVER, so the
        // program could never close until the user pressed Enter. With select()
        // we wake up every 0.5 s and can re-check the "exit" flag.
        // select(highestFd+1, &readSet, NULL, NULL, &timeout):
        //   returns > 0 if input is ready, 0 on timeout, -1 on error.
        fd_set readSet;
        FD_ZERO(&readSet);                  // empty the set
        FD_SET(STDIN_FILENO, &readSet);     // add the keyboard to the set
        struct timeval timeout;
        timeout.tv_sec  = 0;
        timeout.tv_usec = 500000;           // 500000 microseconds = 0.5 s
        int ready = select(STDIN_FILENO + 1, &readSet, NULL, NULL, &timeout);
        if (ready <= 0) {
            continue;                       // nothing typed yet: check "exit" and wait again
        }

        // ---- Read one line --------------------------------------------------
        std::string line;
        if (!std::getline(std::cin, line)) {
            break;                          // keyboard input closed: stop the console
        }

        // ---- Split the line into words/numbers ------------------------------
        // istringstream works like cin, but reads from the text in "line".
        std::istringstream in(line);
        std::string command;
        if (!(in >> command)) {
            continue;                       // empty line: ignore
        }

        // ---- Prepare a Message and the storage its data pointer will point to
        // These variables live until the end of this loop round, which is long
        // enough: MsgSend waits for the reply before we leave this round.
        Message msg;
        std::memset(&msg, 0, sizeof(msg));  // set every byte to 0 (no random leftovers)
        msg.header = false;                 // false = message stays inside this program

        msg_change_heading  heading;        // used by speed / altitude
        msg_change_position position;       // used by position
        int                 seconds = 0;    // used by time
        std::memset(&heading,  0, sizeof(heading));
        std::memset(&position, 0, sizeof(position));

        int  id = 0;
        bool parsedOk = false;              // did the line match a command's format?

        if (command == "help") {
            printHelp();
            continue;
        }
        else if (command == "exit") {
            printLine("Operator console closed.");
            exit = true;
            continue;
        }
        else if (command == "speed") {
            // "in >> a >> b" reads values in order; the whole expression is false if any fails.
            if (in >> id >> heading.VelocityX >> heading.VelocityY >> heading.VelocityZ) {
                heading.ID           = id;
                msg.type             = MessageType::REQUEST_CHANGE_OF_HEADING;
                msg.planeID          = id;
                msg.data             = &heading;           // pointer to the payload
                msg.dataSize         = sizeof(heading);    // payload size in bytes
                parsedOk = true;
            }
        }
        else if (command == "position") {
            if (in >> id >> position.x >> position.y >> position.z) {
                msg.type             = MessageType::REQUEST_CHANGE_POSITION;
                msg.planeID          = id;
                msg.data             = &position;
                msg.dataSize         = sizeof(position);
                parsedOk = true;
            }
        }
        else if (command == "altitude") {
            if (in >> id >> heading.altitude) {
                heading.ID           = id;
                msg.type             = MessageType::REQUEST_CHANGE_ALTITUDE;
                msg.planeID          = id;
                msg.data             = &heading;           // the aircraft reads the 'altitude' field
                msg.dataSize         = sizeof(heading);
                parsedOk = true;
            }
        }
        else if (command == "info") {                      // [NEW] augmented information request
            if (in >> id) {
                msg.type             = MessageType::REQUEST_AUGMENTED_INFO;
                msg.planeID          = id;
                msg.data             = NULL;               // the plane ID is all that is needed
                msg.dataSize         = 0;
                parsedOk = true;
            }
        }
        else if (command == "time") {
            if (in >> seconds) {
                msg.type             = MessageType::CHANGE_TIME_CONSTRAINT_COLLISIONS;
                msg.planeID          = -1;                 // not about one plane
                msg.data             = &seconds;
                msg.dataSize         = sizeof(seconds);
                parsedOk = true;
            }
        }
        else {
            printLine("Unknown command '" + command + "'. Type 'help' for the list.");
            continue;
        }

        if (!parsedOk) {
            printLine("Could not read the numbers for '" + command + "'. Type 'help' for the format.");
            continue;
        }

        // ---- Log it and send it -----------------------------------------------
        logCommand(line);
        if (sendToComputerSystem(msg)) {
            printLine("Operator: command accepted by the Computer System.");
        } else {
            printLine("Operator: command was NOT delivered.");
        }
    }
}
