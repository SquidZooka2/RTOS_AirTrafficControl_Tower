#include <iostream>
#include <iomanip>
#include <memory>
#include <pthread.h>
#include "Aircraft.h"
#include "ATCTimer.h"

using namespace std;
//192.168.141.9

//Coen320_Lab (Task0): Radar Channel name should contain your group name
#define RADAR_CHANNEL_NAME "abdk_Radar" //attach point for AirTrafficControl
/*#define Display_ID "display" //attach point for AirTrafficControl // You need to set this for Part 2 (Display)*/

// Coen320_lab3(Task1):
	// Worker function parameters: (void*)this
	//Note: you need to verify if the thread creation is successful, otherwise print the error

// Part of Task 1: // Worker function: updatePositionThread
void* updatePositionThread(void* arg) {
    Aircraft* aircraft = static_cast<Aircraft*>(arg);
    return reinterpret_cast<void*>(aircraft->updatePosition());
}

// Constructor definition
Aircraft::Aircraft(int id, double x, double y, double z, double sx, double sy, double sz, int t)
    : id(id), posX(x), posY(y), posZ(z), speedX(sx), speedY(sy), speedZ(sz), arrivalTime(t), inAirspace(true) {
	message_id = -1;
	Radar_id = -1;
	airspace = {0, 100000, 0, 100000, 15000, 40000};

	//Task1: Create and set thread to it's planeID so we know which plane updates which thread (for position updating for example)
	if(pthread_create(&thread_id, NULL, updatePositionThread, (void*)this) != 0){
		perror("error: failed to create thread");
	}
}


Aircraft::~Aircraft(){};

//Print current Aircraft data
void Aircraft::printInitialAircraftData() const {
    std::cout << std::left 	<< std::setw(5) << id
    						<< std::setw(5) << arrivalTime
							<< std::setw(5) << posX
							<< std::setw(5) << posY
							<< std::setw(5) << posZ
							<< std::setw(5) << speedX
							<< std::setw(5) << speedY
							<< std::setw(5) << speedZ
							<< "\n";
}


void Aircraft::changeHeading(double Vx, double Vy, double Vz){
	if (Vx > 0) speedX = Vx;
	if (Vy > 0) speedY = Vy;
	if (Vz > 0) speedZ = Vz;
}

//Task 2
Message Aircraft::createEnterAirspaceMessage(int planeID){
	Message msg;
	msg.type = MessageType::ENTER_AIRSPACE;
	msg.planeID = planeID;
	msg.data = 	NULL;  // Allocate dynamically and copy info data
	return msg;
}

//Coen320_Lab3(Task3): complete the createPositionUpdateMessage function with what you learned above
Message Aircraft::createExitAirspaceMessage(int planeID){

	Message msg;
	msg.type = MessageType::EXIT_AIRSPACE;// Use the correct Message type
	msg.planeID = planeID;// Use the passed Plane ID
	msg.data = NULL;

	return msg;
}
//Coen320_Lab3(Task4): complete the createPositionUpdateMessage function with what you learned above
Message Aircraft::createPositionUpdateMessage(int planeID, const msg_plane_info& info) {

    Message msg;
    msg.type = MessageType::POSITION_UPDATE; // Use the correct Message type
    msg.planeID = planeID;// Use the passed Plane ID
    msg.data = (void*)&info;  // Allocate and copy info data

    return msg;

}


int Aircraft::updatePosition() {
    ATCTimer timer(1, 0);
    int currentTime = 0;  // Variable to track current time



    // Wait until the arrival time has passed
    while (currentTime < arrivalTime) {
        timer.waitTimer();  // Wait for 1 second
        ++currentTime;
    }



    //********SEND ENTER AIRSPACE TO RADAR**************
    //Task 5; We open a channel (using it's attachement name) for Radar and make sure it opens successfully.
    Radar_id = name_open(RADAR_CHANNEL_NAME,0); // 0 indicates local look up
    if (Radar_id == -1) {
		perror("Error occurred while creating the channel with Radar");
		return EXIT_FAILURE;
	}

    //Task6; Once the arrival time is reached, send the ENTER_AIRSPACE message
    Message enterAirspaceMessage = createEnterAirspaceMessage(id);

    // Send message
    //Task7: Make sure sending message is successful
    //Parameters: Channel ID, Msg address, size of msg, respond address (0), message size (zero)
    //answer: MsgSend(Radar_id, &createEnterAirspaceMessage, sizeof(createEnterAirspaceMessage),0,0)
    if (MsgSend(Radar_id, &enterAirspaceMessage, sizeof(enterAirspaceMessage), 0, 0) == -1) {
    /*Radar_id is the connection ID which we got from name_open
    &enterAirSpaceMessage pointer to the message were sending
    sizeof... gives how many bytes to write to the buffer
    first 0: address for reply messages which we are not expecting, 0 makes it null since we dont care
    second 0: size of reply buffer, same as first 0*/
    		std::cout << "Failed to send enter message to Radar!\n";
            return EXIT_FAILURE;
	}

    //********SEND UPDATE POSITION TO RADAR**************
    //Task0: Create channel to be reachable by radar that wants to poll the Airplane
    //To chose the polling channel concatenate your group name with the plane id
    //Note: It is critical to not interfere other groups

    std::string id_str = "abdk_" + std::to_string(id); //task 0: radar connection name used for name_attach
    const char* ID = id_str.c_str();         // Convert string to const char*
    name_attach_t* Plane_channel = name_attach(NULL, ID, 0);//"your_group_name_or_id"+std::to_string(id);  // Convert integer id to string
    //connel = name_attach(NULL, ID, 0); // For server

    if (Plane_channel == NULL) {
        std::cerr << "Could not attach plane ID: " << ID << " to channel\n";
        return EXIT_FAILURE;
    }

    // Start the position update loop
    while (true) {
        // Update position based on velocity
        posX += speedX;
        posY += speedY;
        posZ += speedZ;

        // Debug: Print the new position
        std::ostringstream os;
        os << "Plane " << id << " position: (" << posX << ", " << posY << ", " << posZ << ")";
        logLine(os.str());

        // Check if the plane is still within airspace boundaries
        if (posX < airspace.lower_x_boundary || posX > airspace.upper_x_boundary ||
            posY < airspace.lower_y_boundary || posY > airspace.upper_y_boundary ||
            posZ < airspace.lower_z_boundary || posZ > airspace.upper_z_boundary)
        {
            // Send exit airspace message and exit loop if out of bounds
            Message exitAirspaceMessage = createExitAirspaceMessage(id);
            if (MsgSend(Radar_id, &exitAirspaceMessage, sizeof(exitAirspaceMessage), 0, 0) == -1)
            {
                std::cout << "Failed to send exit message to Radar!\n";
                return EXIT_FAILURE;
            }
            break;  // Exit the loop if out of bounds
        }

        // Check for incoming position update requests from Radar
        // Buffer to handle largest message size
        char buffer[sizeof(Message_inter_process)]; // size of message_inter_process because it's the largest message, so we are making sure we can capture any type of message basically
        //Receive ID from the MsgReceive fn. It identifies which sender the message came from so QNX knows who to unblock when we reply
        int rcvid = MsgReceive(Plane_channel->chid, buffer, sizeof(buffer), NULL);

        if (rcvid != -1) {

        	bool isInterProcess = buffer[0] & 0x01; //look at first byte
            // isInterProcess = 1 -> Operator/Comms System is sending the msg
        	if (isInterProcess) {

        	    // Reinterpret the raw receive buffer as the inter-process message struct.
        	    // We received into a generic char buffer because we didn't know which struct type
        		// but once we do the check with isInterProcess, if it's 1 we know its inter-process so we can reinterpret with the correct struct type.
        	    Message_inter_process* receivedMsg = reinterpret_cast<Message_inter_process*>(buffer);

        	    // Dispatch on the command type: each operator request needs a different action
        	    switch (receivedMsg->type) {

        	        case MessageType::REQUEST_CHANGE_OF_HEADING: {
        	            msg_change_heading h;
        	           // we copy the bytes from, receivedMsg into address of h, the last parameter is the numberOfBytes so we use sizeof(h)
        	           // and in this particular case of (req_change_of_heading, if we go into Msg_structs.h we can see this message type has 4 doubles and 1 int
        	            std::memcpy(&h, receivedMsg->data.data(), sizeof(h));
        	            // Apply the new velocity vector: this changes the plane's direction of travel
        	            changeHeading(h.VelocityX, h.VelocityY, h.VelocityZ);
        	            break;   // stop here: without break, execution would fall through into the next case
        	        }

        	        case MessageType::REQUEST_CHANGE_POSITION: {
        	            msg_change_position p;
        	            std::memcpy(&p, receivedMsg->data.data(), sizeof(p));  // unpack the new x, y, z
        	            // Teleport the plane to the requested coordinates; the next
        	            // update step continues moving from here with the current speed
        	            posX = p.x;
        	            posY = p.y;
        	            posZ = p.z;
        	            break;
        	        }

        	        case MessageType::REQUEST_CHANGE_ALTITUDE: {
        	            msg_change_heading h;   // reuses this struct because it has an 'altitude' field
        	            std::memcpy(&h, receivedMsg->data.data(), sizeof(h));
        	            posZ = h.altitude;      // altitude is the Z axis in our airspace model
        	            break;
        	        }

        	        default:
        	            // Any other message type isn't meant for an aircraft (e.g. ENTER_AIRSPACE
        	            // is something the plane SENDS, not receives), so we ignore it
        	            break;
        	    }

        	    // QNX message passing is synchronous: the sender stays blocked in MsgSend()
        	    // until we reply. We must always reply, even with no data, or the
        	    // Communication System would hang forever waiting on this plane.
        	    MsgReply(rcvid, 0, nullptr, 0);

            } else {  //periodic
            	// Message is of type Message
            	Message* receivedMsg = reinterpret_cast<Message*>(buffer);

            	if (receivedMsg->type == MessageType::REQUEST_POSITION) {
            	    msg_plane_info positionData = {id, posX, posY, posZ, speedX, speedY, speedZ};
            	    MsgReply(rcvid, 0, &positionData, sizeof(positionData));
            	}
            }
        }
        else {
        	std::cout << "Messenger ID not found; if statement rcvid failed";
        }

        // Wait for the next time step
        timer.waitTimer();
    }

    name_detach(Plane_channel, 0);
    pthread_exit(NULL);

    return 0;
}


int Aircraft::getArrivalTime() {
	return arrivalTime;
}

int Aircraft::getID(){
	return id;
}



