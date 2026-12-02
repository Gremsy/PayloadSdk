#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadParamChanged(int event, char* param_char, double* param_double);
void onPayloadStatusChanged(int event, double* param);

int main(int argc, char *argv[]) {
    printf("Starting Gimbal Set Mode example...\n");
    rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);
    
    // create payload object
    my_payload = new PayloadRosInterface();

    // register callback function
	my_payload->regPayloadParamChanged(onPayloadParamChanged);
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

    // init connection
    my_payload->connect();

    uint16_t _flags = 0;
	// Need to get the gimbal status flags
	printf("Check the current gimbal status flags \n");
	_flags = my_payload->getGimbalDeviceStatusFlags();

    while(rclcpp::ok()){
		printf("Change gimbal forward flag to AUTOPILOT \n");
		my_payload->setPayloadCameraParam("GB_FW_FLAG", 0, PARAM_TYPE_UINT32);
		usleep(2000000);
		printf("Change gimbal forward flag to ONBOARD_COMPUTER \n");
		my_payload->setPayloadCameraParam("GB_FW_FLAG", 1, PARAM_TYPE_UINT32);
		usleep(2000000);
		
		printf("Change gimbal mode to LOCK \n");
		_flags |= GIMBAL_DEVICE_FLAGS_YAW_LOCK;
		_flags &= ~(1 << 14);					// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);

		printf("Change gimbal mode to FOLLOW \n");
		_flags &= ~GIMBAL_DEVICE_FLAGS_YAW_LOCK;
		_flags &= ~(1 << 14);					// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);

		printf("Change gimbal power to OFF \n");
		_flags |= GIMBAL_DEVICE_FLAGS_RETRACT;
		_flags &= ~(1 << 14);					// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);

		printf("Change gimbal power to ON \n");
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT;
		_flags &= ~(1 << 14);					// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		my_payload->setGimbalMode(_flags);
		usleep(8000000);

		printf("Move gimbal to 20 degrees yaw \n");
		my_payload->setGimbalSpeed(0, 0 , 20, INPUT_ANGLE);
		usleep(3000000);

		printf("Set gimbal return HOME \n");
		_flags |= GIMBAL_DEVICE_FLAGS_NEUTRAL;
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
		_flags &= ~(1 << 14);					// xoa co mapping
		my_payload->setGimbalMode(_flags);
		usleep(100000);
		// reset the control bit
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);

		printf("Set gimbal to Mapping mode \n");
		_flags |= (1 << 14);
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);

		printf("Set gimbal return HOME \n");
		_flags |= GIMBAL_DEVICE_FLAGS_NEUTRAL;
		_flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
		_flags &= ~(1 << 14);					// xoa co mapping
		my_payload->setGimbalMode(_flags);
		usleep(100000);
		// reset the HOME bit
		_flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
		my_payload->setGimbalMode(_flags);
		usleep(3000000);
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
	case PAYLOAD_PARAM_EXT_ACK:{
		printf(" --> Got ack, result %.2f\n", param[0]);
		break;
	}
	default: break;
	}
}

void onPayloadParamChanged(int event, char* param_char, double* param){
	switch(event){
	case PAYLOAD_GB_ATTITUDE:{
		// param[0]: param_index
		// param[1]: value
		printf(" --> Gimbal Mode: %s\n", param_char);
		break;
	}
	default: break;
	}
}
