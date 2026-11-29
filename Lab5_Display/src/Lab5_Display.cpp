#include <iostream>
#include <iomanip>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <utility>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/dispatch.h>
#include "Msg_structs.h" //same as computer
#include <string>
#include <set>
#include <sstream>
static const char* SHM_NAME="/abdk_radar_shared_mem";//change name
static const char* DISPLAY_CHANNEL = "abdk_display";

static std::atomic<bool> running(true); //tells the server thread when to stop
static std::mutex alertLock;
static std::vector<std::pair<int,int>> alerts;
static std::set<int> trackedPlanes; //contains planes which the operator explicitly requested info on
static std::vector<std::string> commandLog;



static void printGrid(const msg_plane_info* planes, int count){
	const int gridSize = 20;//20x20 grid, only displaying the X, Y plane
	const double cell = 100000/gridSize; //airspace is 100km by 100km, so each cell is 100km over 20
	std::string grid[gridSize][gridSize]; //represent as a matrix
	for(int row = 0; row < gridSize; row++){
		for(int col = 0; col < gridSize; col++){
			grid[row][col]= " .";//represent an empty cell with a dot, use a space so each cell is 2 chars so they are evenly spaced
		}
	}
	for(int i = 0; i < count; i++){
		int planeCol = (int)(planes[i].PositionX/cell);//gives X coordinate of plane normalized to grid size
		int planeRow = (int)(planes[i].PositionY/cell);//gives Y coordinate of plane normalized to grid size

		//make sure col and row are within bounds
		if(planeCol < 0){
			planeCol = 0;
		}
		if(planeCol >= gridSize){
			planeCol = gridSize - 1;
		}
		if(planeRow < 0){
			planeRow = 0;
		}
		if(planeRow >= gridSize){
			planeRow = gridSize - 1;
		}


		std::string& s = grid[gridSize - 1 - planeRow][planeCol];//since the grid origin is bottom left corner, order of rows must be inverted
		if(s == " ."){
			grid[gridSize - 1 - planeRow][planeCol] = " " + std::to_string(planes[i].id);
		}
		else{
			grid[gridSize - 1 - planeRow][planeCol] = " *";
		}
	}
        std::cout<<"Grid View, Each cell represents 5kmx5km area, * indicates several planes in a cell\n";

        std::cout<<"      +"<<std::string(gridSize*3, '-')<<"+\n";           // top border
        for(int row = 0; row < gridSize; row++){
                std::cout<<std::setw(5)<<(int)((gridSize - row) * cell / 1000)<<" |";   // Y label (km) at the top edge of the row
                for(int col = 0; col < gridSize; col++){
                        std::cout<<grid[row][col]<<" ";
                }
                std::cout<<"|\n";                                                // right border
        }
        std::cout<<"      +"<<std::string(gridSize*3, '-')<<"+\n";           // bottom border
        std::cout<<"       0"<<std::string(gridSize*3 - 4, ' ')<<"100 X(km)\n";   // X axis: 0 to 100 km
	}



static void printAugmented(const msg_plane_info p){
	std::cout<<"Plane: "<<p.id
		<<" ALT: "<<p.PositionZ
		<<" Speed: ("<<p.VelocityX<<", "<<p.VelocityY<<", "<<p.VelocityZ<<")"
		<<" Position: ("<<p.PositionX<<", "<<p.PositionY<<", "<<p.PositionZ<<")\n";
}


static void collisionServer(name_attach_t* attach){
//IPC server: Waits for messages from computer
	while(running){
		Message_inter_process msg;
		int rcvid = MsgReceive(attach->chid, &msg, sizeof(msg), nullptr);
		/*
			chid specifies which channel to listen to
			&msg, sizeof(msg) point to and specify the message buffer
			nullptr indicates that sender info is irrelevalt
			returns a receive id which is used to reply
		*/
		if(rcvid == -1 || rcvid == 0){//no reply so keep looping
			continue;
		}
		int reply = 0;
		MsgReply(rcvid, 0, &reply, sizeof(reply));//unblocks sender

		 // [NEW] An operator command was delivered to a plane (forwarded by the
		// Communications System). Show it right away, and track the plane so its
		// new flight level, speed and position appear on every refresh.
		if(msg.type == MessageType::REQUEST_CHANGE_OF_HEADING ||
		  msg.type == MessageType::REQUEST_CHANGE_ALTITUDE ||
		  msg.type == MessageType::REQUEST_CHANGE_POSITION){
		std::ostringstream os;
		os << std::fixed << std::setprecision(0) << "[OPERATOR COMMAND] Plane " << msg.planeID << ": ";
		if(msg.type == MessageType::REQUEST_CHANGE_POSITION && msg.dataSize == sizeof(msg_change_position)){
		msg_change_position p;
		std::memcpy(&p, msg.data.data(), sizeof(p));
		os << "moved to (" << p.x << ", " << p.y << ", " << p.z << ")";
		} else if(msg.dataSize == sizeof(msg_change_heading)){
		msg_change_heading h;
		std::memcpy(&h, msg.data.data(), sizeof(h));
		if(msg.type == MessageType::REQUEST_CHANGE_ALTITUDE){
		os << "new altitude " << h.altitude << " (FL" << static_cast<int>(h.altitude / 100) << ")";
		} else {
		os << "new speed (" << h.VelocityX << ", " << h.VelocityY << ", " << h.VelocityZ << ")";
		}
		}
		{
		std::lock_guard<std::mutex> lock(alertLock);
		trackedPlanes.insert(msg.planeID);
		}
		std::cout << (os.str() + "\n");
		continue;
		}
		if(msg.type == MessageType::REQUEST_AUGMENTED_INFO){
			if(msg.dataSize == sizeof(msg_plane_info)){
				msg_plane_info p;
				std::memcpy(&p, msg.data.data(), sizeof(p));
				std::lock_guard<std::mutex> lock(alertLock);
				trackedPlanes.insert(p.id);
			}
			continue;
		}
		if(msg.type != MessageType::COLLISION_DETECTED){//no reply needed, this server only handles collisions
			continue;
		}

		//message data is msg.data is of type array<pairs>, and its size in bytes is msg.dataSize; so the number of pairs is equal to (size in bytes) / (size of pair)
		size_t pairSize = sizeof(std::pair<int,int>);
		size_t n = msg.dataSize / pairSize;
		size_t bufferSize = msg.data.size()/pairSize;
		if(n > bufferSize){
			continue; //message data is bigger than buffer size
		}

		//all passes have been checked, save the message's pairs for the main thread to handle
		std::lock_guard<std::mutex> lock(alertLock);//required to push alerts to shared memory, it gets gets destroyed (released) at the end of the while loop
		for(size_t i = 0; i < n; i++){
			std::pair<int,int> pairI;
			//size_t pairSize = sizeof(pairI)
			std::memcpy(&pairI, msg.data.data() + i * pairSize, pairSize); //copy one pair at a time, explain this in depth more
				/*
					msg.data is a 256 byte array
					adding i*pairSize is used to advance through the buffer, by advancing by pairSize, each iteration copies a single pair to pairI
					msg.data.data() + i * pairSize: this is a pointer to the memory we wish to copy
				*/
			alerts.push_back(pairI);
		}
	}
}

int main(){
	//Start the IPC server and create the connection with the Computer
	name_attach_t* attach  = name_attach(nullptr, DISPLAY_CHANNEL, 0);
	if(attach == nullptr){
		std::cout<<"Failed_Name_Attach";
		return -1;
	}

	//define IPC server thread
	std::thread server(collisionServer, attach);

	int sharedMem;
	while((sharedMem = shm_open(SHM_NAME, O_RDONLY, 0666)) == -1){//loop until radar created the object
		/*
			shm_open accepts the shared memory name,
			O_RDONLY is just a flag that says the shared_memory is read only
			0666 are the shared memory's permissions in octal, all 6s means everyone ahs read/write access
			shm_open returns -1 if the SHM_NAME is not found
		*/
		std::cout << "Waiting for radar to create shared memory\n";
		sleep(1);
	}
	const SharedMemory* sharedMemory = (const SharedMemory*)mmap(nullptr, sizeof(SharedMemory), PROT_READ, MAP_SHARED, sharedMem, 0);
	/*
		the first argument is the address where the shared memory should be placed, nullptr lets the OS decide
		mmap lreturns a pointer to a shared memory object
		sizeof(SharedMemory) just states how many bytes mmap should link
		PROT_READ is a flag saying read only
		MAP_SHARED is flag saying that the shared memory for the display and radar are the same bytes in memory, not a copy
		the last argument is offset in bytes, since we want the full shared memory we use 0 offset
	*/
	if(sharedMemory == MAP_FAILED){
		std::cout<<"Shared Memory Failed";
		return -1;
	}

	//Main Loop: Refreshes every second.
	bool firstPlaneSpotted = false;//stops the loop from quiting when state is "empty"
	while(true){
		//read the radars's state
		bool empty = sharedMemory->is_empty.load();
		int count = sharedMemory->count;

		//print table header
		std::cout<<"===ATC Display (Radar Time " << sharedMemory->timestamp<<")===\n"
				<<std::left<<std::setw(10)<<"ID"
				<<std::right<<std::setw(10)<<"X"<<std::setw(10)<<"Y"<<std::setw(10)<<"Z"
				<<std::setw(10)<<"VX"<<std::setw(10)<<"VY"<<std::setw(10)<<"VZ\n";

		if(empty || count == 0){
			std::cout<<"No aircraft in airspace\n";
		}

		else{
			firstPlaneSpotted = true;
			//iterate over planes and print their ID, pos, and speed
			for(int i = 0; i < count; i++){
				const msg_plane_info& p = sharedMemory->plane_data[i];
				std::cout<<std::left<<std::setw(10)<<p.id<<std::right
				<<std::setw(10)<<p.PositionX<<std::setw(10)<<p.PositionY<<std::setw(10)<<p.PositionZ
				<<std::setw(10)<<p.VelocityX<<std::setw(10)<<p.VelocityY<<std::setw(10)<<p.VelocityZ<<"\n";
			}
			//print grid view
			printGrid(sharedMemory->plane_data, count);
		}

		{//braces make the mutex local to this. without it the mutex would be held for the second long sleep unnecessarily
			std::lock_guard<std::mutex> local(alertLock);//add a comment here describing this

			std::set<int> stillInAirspace;
			for(int i = 0; i < (empty ? 0 : count); i++){
				const msg_plane_info& p = sharedMemory->plane_data[i];
				if(trackedPlanes.count(p.id)){
					printAugmented(p);
					stillInAirspace.insert(p.id);
				}
			}
			trackedPlanes = stillInAirspace;


			for(const auto& line : commandLog){
				std::cout<<line<<"\n";
			}
			commandLog.clear();

			std::set<std::pair<int,int>> printed;
			for(const auto& a : alerts){//iterate over all current alerts then clear them
				if(printed.insert(a).second){
					std::cout<<"COLLISION WARNING: Aircrafts: " << a.first<< " and "<<a.second<<"\n";
				}
			}
			alerts.clear();
		}
		if(empty&&firstPlaneSpotted){
			break;
		}
		sleep(5);
	}
	//shut down sequence
	std::cout<<"Display shut down sequence started.\n";
	running = false;//makes server loop close
	name_detach(attach, 0); //shuts down the channel, which will also unblock the the server (if it is blocked)
	server.join(); //wait for server to finish running
	munmap((void*)sharedMemory, sizeof(SharedMemory)); //disconnects from the radars shared memory (undoes the mmap() call from main())
	close(sharedMem); //closes connection to shared memory
	std::cout<<"Display shut down sequence completed.\n";

}
