#include "AirTrafficControl.h"
#include "Radar.h"
#include "ATCTimer.h"
#include <string>

// Global tick counter
uint64_t tick_counter = 0; // Counter for time ticks
std::atomic<bool> running(true);  // Flag to control the timer thread

// Function to increment the tick_counter every second
void timer_tick() {
    configureRealTimeThread(PRIO_CLOCK, "Clock");   // [NEW] global clock: highest priority, CPU 0
    while (running) {
        std::this_thread::sleep_for(std::chrono::seconds(1));  // Sleep for 1 second
        tick_counter++;  // Increment the tick counter
        //std::cout << "Tick counter: " << tick_counter << std::endl;  // Optionally print it
    }
}


int main(int argc, char* argv[]) {   // [CHANGED] the input file can be passed as an argument
    // [NEW] Pin to CPU 0 and use the 1 s priority. The Radar's ATCTimer is created
    // by this thread (in the Radar constructor), so its pulses get this priority,
    // which is the Radar polling thread's rate-monotonic priority.
    configureRealTimeThread(PRIO_PERIOD_1S, "ATC main");

    // Create the AirTrafficControl instance
    AirTrafficControl atc;

    // [NEW] e.g. ./ATC /tmp/planes_high.txt  (default: the original file)
    std::string inputFile = (argc > 1) ? argv[1] : "/tmp/planes_2.txt";
    atc.readPlanesFromFile(inputFile);  // Ensure the file is in the correct directory

    Radar radar(tick_counter);

    // Start a timer thread to increment tick_counter every second
    std::thread timer_thread(timer_tick);

    atc.startPlanes();

    if (atc.areAllPlanesFinished()) {
    	std::cout << "Main function received signal that all aircraft are inactive.\n";
    	running = false;  // Stop the timer thread
    	timer_thread.join();  // Wait for the timer thread to finish
    }
    return 0;
}
