#include "stdio.h"
#include <iostream>
#include <string>
#include <mutex>

#include "payload_ros_interface.hpp"

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadInfoChanged(int event, std::vector<std::string> info);

int main(int argc, char *argv[]){
	printf("Starting get component info example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);

	// creat payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

    // register callback function 
	my_payload->regPayloadInfoChanged(onPayloadInfoChanged);

	// check payload messages
	while(rclcpp::ok()){
		// send trigger command
		my_payload->getPayloadComponentBasicInformation();
		
		usleep(1000000);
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

void onPayloadInfoChanged(int event, std::vector<std::string> info){
    
    switch(event){
    case PAYLOAD_COMP_INFO:{
        printf(" --> Got Component Info,\n");
        printf(" -->  Model name: %s,\n", info[0].c_str());
        printf(" -->  Software version: %s,\n", info[1].c_str());
        printf(" -->  Serial number: %s,\n", info[2].c_str());
        break;
    }
    default: break;
    }
}