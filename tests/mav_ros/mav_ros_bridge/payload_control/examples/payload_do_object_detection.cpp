#include "stdio.h"
#include <string>
using namespace std;

#include "payload_ros_interface.hpp"

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);

int main(int argc, char *argv[]){
	printf("Starting Object Detection example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);

	// create payloadsdk object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

    printf("Set view source to EO! \n");
	my_payload->setPayloadCameraParam("C_SOURCE", 1, PARAM_TYPE_UINT32);
	usleep(500000);

	printf("Enable object detection, delay in 10 secs \n"); 
	my_payload->setPayloadCameraParam("TRACK_MODE", 1, PARAM_TYPE_UINT32);

	usleep(10000000);

	printf("Disable object detection. Exit! \n");
	my_payload->setPayloadCameraParam("TRACK_MODE", 0, PARAM_TYPE_UINT32);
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
