/**
 * This sample will show you how to control the FFC in the thermal camera of the payload
 * 1. Set/Get FFC mode: Auto / Manual
 * 2. Trigger FFC, you will hear the "click" from the camera 
 **/
#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);

int ffc_trigger_cnt_max=5;
int ffc_trigger_cnt = 0;


int main(int argc, char *argv[]){
	printf("Starting IR FFC Control example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);

	// creat payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	printf("[IR] Forcing view source to IR...\n");
	my_payload->setPayloadCameraParam("C_SOURCE", 2, PARAM_TYPE_UINT32);

	// change FFC mode to Auto
	my_payload->setPayloadCameraFFCMode(FFC_MODE_AUTO);
	printf("Change FFC to Auto, waiting for 5secs. \n");
	usleep(5000000);

	// change FFC mode to Manual
	my_payload->setPayloadCameraFFCMode(FFC_MODE_MANUAL);
	printf("Change FFC to Manual, waiting for 5secs. \n");
	usleep(5000000);
	
	// check payload messages
	while(rclcpp::ok()){
		if(ffc_trigger_cnt < ffc_trigger_cnt_max){
			ffc_trigger_cnt++;
			printf("Trigger FFC, %d \n", ffc_trigger_cnt);
			my_payload->setPayloadCameraFFCTrigg();
			usleep(3000000);
		}
		else{
			break;
		}
	}

	printf("Done. Exit... \n");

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
