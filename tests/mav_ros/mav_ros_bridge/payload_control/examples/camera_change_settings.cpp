#include <csignal>
#include <cstdio>
#include <unistd.h>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadParamChanged(int event, char* param_char, double* param_double);

int main(int argc, char *argv[]) {
    printf("Starting camera change setting example...\n");
    rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

    // create payload object
    my_payload = new PayloadRosInterface();

    // init connection
    my_payload->connect();

    // register callback function
    my_payload->regPayloadParamChanged(onPayloadParamChanged);

    // change setting of RC_MODE to STANDARD
	my_payload->setPayloadCameraParam("RC_MODE", 1, PARAM_TYPE_UINT32);

	// change setting of OSD_MODE to STATUS to view Zoom factor
	my_payload->setPayloadCameraParam("OSD_MODE", 2, PARAM_TYPE_UINT32);
	
	printf("------------------------> Init values \n");
	// request to read all settings of payload, then check the RC_MODE setting
	my_payload->getPayloadCameraSettingList();
	usleep(3000000);

	printf("\nChange some params\n");

	// request to read all settings of payload to verify
	printf("------------------------> Changed values \n");
	my_payload->getPayloadCameraSettingList();
	usleep(3000000);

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

void onPayloadParamChanged(int event, char* param_char, double* param){
	switch(event){
	case PAYLOAD_CAM_PARAMS:{
		// param[0]: param_index
		// param[1]: value
		printf(" --> Param_id: %s, value: %.2f\n", param_char, param[1]);
		break;
	}
	default: break;
	}
}


