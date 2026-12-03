/**
 * This sample will send the commands to restart apps
 **/

#include "stdio.h"
#include <iostream>
#include <chrono>

#include "payload_ros_interface.hpp"

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>
#include <mav_ros_bridge_msgs/msg/mav_result.hpp> 

using mav_ros_bridge_msgs::msg::MavCmd;
using mav_ros_bridge_msgs::msg::MavResult;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);

int main(int argc, char *argv[]){
	printf("Starting Restart apps example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// creat payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

	int rq_app_id = 0;
	// The app of the app need to be restarted
	// 0: payload app
	// 1: streaming app
	// 2: tracking app
	// 3: web ui app
	// 4: gimbal app
	// 5: reboot payload

	while(rclcpp::ok()){
		// send command to restart the payload app
		rq_app_id = 0;
		my_payload->setPayloadRestartApps(rq_app_id);
		usleep(5000000); // do nothing

		printf("Exit after sending the restart command. \n");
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

void onPayloadStatusChanged(int event, double* param){
	switch(event){
	case PAYLOAD_ACK:{
		if(param[0] == MavCmd::MAV_CMD_USER_4){
			// param[0]: command
			// param[1]: result
			// param[2]: progress
			printf("Got PAYLOAD_ACK for command %.2f with status %.2f, progress: %.2f\n", param[0], param[1], param[2]);
		}
		break;
	}
	default: break;
	}
}