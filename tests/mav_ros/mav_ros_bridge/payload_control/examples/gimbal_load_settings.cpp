#include <cstdio>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadParamChanged(int event, char* param_char, double* param);
void onPayloadStatusChanged(int event, double* param);

int main(int argc, char *argv[]){
	printf("Starting LoadPayloadGimbalSettings example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadParamChanged(onPayloadParamChanged);
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

	usleep(500000);

	// request to read all settings from the gimbal
	// you can use this command get all params with index and id_string
	my_payload->getPayloadGimbalSettingList();

	// request to read a specific param by index
	// my_payload->getPayloadGimbalSettingByIndex(0);

	// request to read a specific param by id_string
	// my_payload->getPayloadGimbalSettingByID("VERSION_X");

	while(rclcpp::ok()){
		// main loop
		usleep(10000000);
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

void onPayloadParamChanged(int event, char* param_char, double* param){
	// printf("%s %d \n", __func__, event);
	switch(event){
	case PAYLOAD_CAM_PARAMS:{
		// param[0]: param_index
		// param[1]: value
		printf(" --> Payload_param: %s, value: %.2f\n", param_char, param[1]);
		break;
	}
	case PAYLOAD_GB_PARAMS:{
		// param[0]: param_index
		// param[1]: value
		printf("--> Gimbal_param: id: %s, index: %.f, value: %.f\n", param_char, param[0], param[1]);
		break;
	}
	
	default: break;
	}
}

void onPayloadStatusChanged(int event, double* param){
	
	switch(event){
	case PAYLOAD_PARAM_EXT_ACK:{
		// printf(" --> Got ack, result %.2f\n", param[0]);
		break;
	}
	case PAYLOAD_PARAMS:{
		// param[0]: param index
		// param[1]: value
		if(param[0] == PARAM_EO_ZOOM_LEVEL){
			printf("Payload EO_ZOOM_LEVEL: %.2f \n", param[1]);
		}
		break;
	}
	default: break;
	}
}