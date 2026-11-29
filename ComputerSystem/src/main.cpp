#include "ComputerSystem.h"
#include "OperatorConsole.h"
#include "CommunicationsSystem.h"

int main() {
    // Each object below owns a thread that starts working as soon as the object is created.
    ComputerSystem computerSystem;

    // Create the Communications System first, so its channel ("abdk_comms") exists
    // before the Computer System tries to forward a command to it.
    CommunicationsSystem comms;

    // Start monitoring shared memory. This also starts the Computer System's
    // "listen for operator commands" thread.
    if (!computerSystem.startMonitoring()) {
        std::cerr << "Failed to start monitoring." << std::endl;
        return 1;   // objects are cleaned up automatically on return
    }

    // Create the console LAST, so the Computer System is already listening when
    // the operator can first type something.
    OperatorConsole console;

    // Wait here until the monitoring thread finishes (all planes have left).
    computerSystem.joinThread();

    std::cout << "Monitoring stopped. Exiting main." << std::endl;

    // When main ends, the objects are destroyed in REVERSE order of creation:
    // console, then comms, then computerSystem. Each destructor stops its own thread.
    return 0;
}
