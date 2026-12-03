#include <atomic>
#include <chrono>
#include <cstdio>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

struct Config {
    float pitch = 0.0f;
    float yaw   = 0.0f;
    bool pitch_set = false;
    bool yaw_set   = false;
};

Config parseArgs(int argc, char* argv[]) {
    Config config;
    int opt;

    while ((opt = getopt(argc, argv, "p:y:")) != -1) {
        switch (opt) {
            case 'p': {
                char* end;
                config.pitch = std::strtof(optarg, &end);
                if (*end != '\0') {
                    std::cerr << "Invalid pitch value\n";
                    std::exit(1);
                }
                config.pitch_set = true;
                break;
            }
            case 'y': {
                char* end;
                config.yaw = std::strtof(optarg, &end);
                if (*end != '\0') {
                    std::cerr << "Invalid yaw value\n";
                    std::exit(1);
                }
                config.yaw_set = true;
                break;
            }
            default:
                std::cerr << "Usage: " << argv[0] << " -p <pitch> -y <yaw>\n";
                std::exit(1);
        }
    }

    if (!config.pitch_set || !config.yaw_set) {
        std::cerr << "Error: both -p and -y options are required.\n";
        std::cerr << "Usage: " << argv[0] << " -p <pitch> -y <yaw>\n";
        std::exit(1);
    }

    return config;
}
void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param){
	// printf("%s %d \n", __func__, event);
	switch(event){
    case PAYLOAD_GB_ATTITUDE:{
		// param[0]: pitch
		// param[1]: roll
		// param[2]: yaw

		printf("Mount Orient : Pich: %.2f - Roll: %.2f - Yaw: %.2f\n", param[0], param[1], param[2]);
		break;
	}
	default: break;
	}
}

int main(int argc, char *argv[]){
	printf("Starting Gimbal Move Angle example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	Config cfg = parseArgs(argc, argv);

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

    uint16_t _flags = 0;
	// Need to get the gimbal status flags
	printf("Check the current gimbal status flags \n");
	_flags = my_payload->getGimbalDeviceStatusFlags();

	printf("Set gimbal to FOLLOW mode \n");
	_flags &= ~GIMBAL_DEVICE_FLAGS_YAW_LOCK;
    _flags &= ~(1 << 14);					// xoa co
    _flags &= ~GIMBAL_DEVICE_FLAGS_NEUTRAL;	// xoa co
    _flags &= ~GIMBAL_DEVICE_FLAGS_RETRACT; // xoa co
    my_payload->setGimbalMode(_flags);
	usleep(100000);

    // register function to recieve MAVlink msg ID : MAVLINK_MSG_ID_MOUNT_ORIENTATION
    my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

	printf("Move gimbal pitch to %.2f deg, yaw to %.2f deg\n", cfg.pitch, cfg.yaw);

#if 0
	// for control the gimbal using MAVLink protocol v2
	// has limitation for yaw (-180:180), for pitch(-90:90)
	my_payload->setGimbalSpeed(cfg.pitch, 0 , cfg.yaw, INPUT_ANGLE);

#else
	// use this function to control the gimbal using command_long
	// no limitation range
	// only comaptible with the payload software v3.1.x and gimbal firmware v7.8.9 or higher
	my_payload->setGimbalMove_MAVLinkV1(cfg.pitch, 0 , cfg.yaw, INPUT_ANGLE);
#endif
	usleep(5000000);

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
