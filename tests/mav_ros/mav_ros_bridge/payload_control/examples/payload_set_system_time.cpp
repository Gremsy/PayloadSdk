/**
 * This sample will send the SYSTEM TIME to the payload
 **/

#include "stdio.h"
#include <iostream>
#include <chrono>

#include "payload_ros_interface.hpp"

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);

// Function to get the epoch time
long long getEpochTimeInMicroseconds() {
    // Get current time point
    auto now = std::chrono::system_clock::now();

    // Convert to time since epoch in microseconds
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch());
    
    return duration.count();
}

int main(int argc, char *argv[]){
	printf("Starting SendSystemTime example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// creat payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	int msg_cnt = 0;
	int boot_time_ms = 0;

	while(rclcpp::ok()){
		// send sample sysytem time
        msg::SystemTime sys_time;
		sys_time.time_boot_ms = boot_time_ms;
		boot_time_ms += 100;	// need to add boot time of your system here
		sys_time.time_unix_usec = getEpochTimeInMicroseconds();	// in epoc time

		my_payload->sendPayloadSystemTime(sys_time);
		printf("Send Sytem Time to payload: %d, %ld\n", msg_cnt++, sys_time.time_unix_usec);

		usleep(1000000); // 1000ms, 1Hz
	}

    my_payload->disconnect();
    delete my_payload;
    rclcpp::shutdown();
	return 0;
}

void quit_handler(int sig) {
    (void)sig;
    printf("\nTERMINATING AT USER REQUEST \n\n");

    _exit(0);
}

