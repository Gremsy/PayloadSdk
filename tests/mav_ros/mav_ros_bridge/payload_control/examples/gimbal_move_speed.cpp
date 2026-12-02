#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);

int main(int argc, char *argv[]){
	printf("Starting Gimbal Move Speed example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

	printf("Set gimbal RC mode \n");
	my_payload->setPayloadCameraParam("RC_MODE", 1, PARAM_TYPE_UINT32);
	usleep(100000);

	printf("Move gimbal yaw to the right 20 deg/s, delay in 5secs \n");
	my_payload->setGimbalSpeed(0, 0 , 20, INPUT_SPEED);
	usleep(5000000);

	printf("Move gimbal yaw to the left 20 deg/s, delay in 5secs \n");
	my_payload->setGimbalSpeed(-0, -0 , -20, INPUT_SPEED);
	usleep(5000000);

	printf("Keep gimbal stop, delay in 5secs \n");
	my_payload->setGimbalSpeed(0, 0 , 0, INPUT_SPEED);
	usleep(500000);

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
	case PAYLOAD_GB_ATTITUDE:{
		// param[0]: pitch
		// param[1]: roll
		// param[2]: yaw

		printf("Pich: %.2f - Roll: %.2f - Yaw: %.2f\n", param[0], param[1], param[2]);
		break;
	}
	default: break;
	}
}