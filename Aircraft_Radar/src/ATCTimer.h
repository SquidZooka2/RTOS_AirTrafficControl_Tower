/*
 * The cTimer class is designed to manage and operate a hardware timer,
 * particularly in a real-time using a message-passing mechanism to handle timer events.
 *
 * GOAL: manage periodic tasks that need to be executed at specific time intervals.
 * For example, we need to manage the updatePosition of our planes
 *
 * *****Timer Setup and Management*****:
 * The class creates and manages a periodic timer. This timer can be configured to expire
 * at a specific time and then repeat itself at the set interval.
 * It uses system calls and libraries (timer_create, SIGEV_PULSE_INIT, timer_settime)
 * to create and control the timer.
 *
 * The constructor (cTimer::cTimer) initializes the timer, setting up a message
 * channel and attaching a signal event for handling timer interrupts or pulses.
 * The timer is then set with an initial expiration time (sec, msec) and a periodic interval.
 *
 * *****Message Handling for Timer Events:*****
 * The timer pulses (interrupts) are communicated via message passing.
 * The class uses a message channel (ChannelCreate and MsgReceive) to receive signals
 * when the timer expires. The waitTimer function blocks until a timer pulse occurs,
 * indicating that the timer's set interval has elapsed. This could be useful in systems
 * where an application needs to wait for periodic events (e.g., sensor sampling, task scheduling).
 *
 * *****Time Measurement****:
 * The class provides a mechanism to measure elapsed time by using the system's clock cycles.
 * Uses tick() and tock() to find elapsed time
 *
 * ***Customize timer****
 * Users can customize the timer's interval by specifying seconds and milliseconds
 * (via the setTimerSpec function)
 *
 */

#ifndef ATCTIMER_H_
#define ATCTIMER_H_

#include <stdio.h>
#include <iostream>
#include <time.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#include <sync.h>
#include <sys/siginfo.h>
#include <sys/neutrino.h>
#include <sys/netmgr.h>
#include <sys/syspage.h>
#include <inttypes.h>
#include <stdint.h>
#include <sched.h>     // [NEW] SCHED_FIFO, sched_param
#include <string>      // [NEW] ExecStats
#include <sstream>     // [NEW] ExecStats
#include <iomanip>     // [NEW] ExecStats
#include <cstring>     // [NEW] memset, strerror

class ATCTimer {
	int channel_id;  		// The ID of the message channel
	int connection_id;		// The ID for the connection to the timer

	// Structure for timer signal event
	struct sigevent sig_event;

	// Structure for timer specification (time intervals)
	struct itimerspec timer_spec;

	// Timer identifier
	timer_t timer_id;

	char msg_buffer[100];			// Buffer for receiving messages

	// Clock-related variables
	uint64_t cycles_per_sec; 			// Cycles per second, for time calculation
	uint64_t tick_cycles, tock_cycles;	// Variables to store cycle counts for time measurement
public:
	// Constructor to initialize timer with seconds and milliseconds
	ATCTimer(uint32_t,uint32_t);


	// Function to set the timer specifications (time intervals)
	void setTimerSpecification(uint32_t,uint32_t);

	// Function to block until the timer expires
	void waitTimer();

	// Function to start the timer
	void startTimer();

	// Function to record the current time for tick
	void tick();
	// Function to calculate the elapsed time since the last tick
	double tock();

	virtual ~ATCTimer(); //destructor
};

// ============================================================================
// [NEW] Real-time helpers shared by all tasks
//
// Rate-monotonic priority assignment (QNX: higher number = higher priority).
// Shorter period -> higher priority:
//   Global clock (tick counter)                                    -> 31
//   Period 1 s  : aircraft threads, radar polling, collision check -> 30
//   Period 5 s  : display refresh (display.cpp uses the same value) -> 25
//   Period 30 s : airspace history logger                          -> 20
//   Sporadic    : operator console, command listener, comms,
//                 radar arrival/departure listener (handled by
//                 periodic polling with timeouts)                  -> 15
// ============================================================================
const int PRIO_CLOCK      = 31;
const int PRIO_PERIOD_1S  = 30;
const int PRIO_PERIOD_5S  = 25;
const int PRIO_PERIOD_30S = 20;
const int PRIO_SPORADIC   = 15;

// [NEW] Call as the FIRST line of a thread function, before creating any
// ATCTimer in that thread (the timer pulses are delivered at the priority the
// thread has when the timer is created).
//  - pins the calling thread to CPU 0 (all tasks share a single processor)
//  - sets its SCHED_FIFO priority
inline void configureRealTimeThread(int priority, const char* who) {
    if (ThreadCtl(_NTO_TCTL_RUNMASK, (void*)(uintptr_t)0x1) == -1) {
        std::cerr << who << ": could not pin thread to CPU 0 (" << strerror(errno) << ")\n";
    }
    struct sched_param param;
    std::memset(&param, 0, sizeof(param));
    param.sched_priority = priority;
    int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (err != 0) {
        std::cerr << who << ": could not set priority " << priority
                  << " (" << strerror(err) << ")\n";
    }
}

// [NEW] Best / worst / average execution time of one periodic task, in ms.
// Fill it with tick()/tock() around the work part of each period (not the wait).
// Each ExecStats object is used by one thread only, so no lock is needed.
struct ExecStats {
    std::string name;
    double best  = 1e18;
    double worst = 0.0;
    double total = 0.0;
    unsigned long count = 0;

    explicit ExecStats(const std::string& taskName) : name(taskName) {}

    void add(double ms) {
        if (ms < best)  best  = ms;
        if (ms > worst) worst = ms;
        total += ms;
        ++count;
    }

    std::string report() const {
        std::ostringstream os;
        os << std::fixed << std::setprecision(4) << "[EXEC TIME] " << name
           << ": samples=" << count;
        if (count > 0) {
            os << "  best=" << best << " ms  worst=" << worst
               << " ms  avg=" << (total / count) << " ms";
        }
        return os.str();
    }
};

#endif /* ATCTIMER_H_ */
