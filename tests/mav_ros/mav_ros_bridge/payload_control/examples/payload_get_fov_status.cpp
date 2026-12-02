#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double *param);


int main(int argc, char *argv[]) {
    printf("Starting get fov status example...\n");
    rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);
    
    // create payload object
    my_payload = new PayloadRosInterface();

    // init  connection
    my_payload->connect();

    // register callback function 
    my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

    while(rclcpp::ok()){
		
		my_payload->getPayloadCameraFOVStatus(CAMERA_EO);
		usleep(500000); // 500ms, 2Hz

		my_payload->getPayloadCameraFOVStatus(CAMERA_IR);
		usleep(500000); // 500ms, 2Hz
	}
}

void quit_handler(int sig) {
    (void)sig;
    printf("\nTERMINATING AT USER REQUEST \n\n");

    _exit(0);
}

void onPayloadStatusChanged(int event, double* param){
	// return;
	switch(event){
	case PAYLOAD_PARAM_CAM_FOV_STATUS:{
		// param[0]: camera id
		// param[1]: hfov
		// param[2]: vfov

		printf("Camera ID: %.2f - HFOV: %.2f - VFOV: %.2f \n", param[0], param[1], param[2]);
		break;
	}
	default: break;
	}
}
