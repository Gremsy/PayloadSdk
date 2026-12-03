#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface* my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);

int main(int argc, char *argv[]){
	printf("Starting IR setZoom example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

    // register callback function
    my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

	// set view source
    printf("Set view source to IR! \n");
	my_payload->setPayloadCameraParam("C_SOURCE", 2, PARAM_TYPE_UINT32);
    usleep(1000000);

    printf("Set zoom level to 1x ! \n");
	my_payload->setPayloadCameraParam("C_T_ZOOM", 0, PARAM_TYPE_UINT32);
    usleep(3000000);

    // zoom step
    printf("Zoom In 4 times! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_IN); // zoom in
    usleep(1000000); // sleep 1s
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_IN); // zoom in
    usleep(1000000); // sleep 1s
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_IN); // zoom in
    usleep(1000000); // sleep 1s
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_IN); // zoom in
    usleep(1000000); // sleep 1s
    printf("Zoom Out 2 times! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_OUT); // zoom out
    usleep(1000000); // sleep 1s
    my_payload->setCameraZoom(ZOOM_TYPE_STEP, ZOOM_OUT); // zoom out
    usleep(1000000); // sleep 1s

    // zoom continuous
    printf("Start Zoom In! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_CONTINUOUS, ZOOM_IN); // zoom in
    usleep(5000000); // sleep 5s
    printf("Stop Zoom! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_CONTINUOUS, ZOOM_STOP); // stop zoom
    usleep(2000000); // sleep 2s
    printf("Start Zoom Out! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_CONTINUOUS, ZOOM_OUT); // zoom out
    usleep(7000000); // sleep 7s
    printf("Stop Zoom! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_CONTINUOUS, ZOOM_STOP); // stop zoom
    usleep(2000000); // sleep 2s

    // zoom range
    printf("Zoom Range 50%! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_RANGE, 50.0); // zoom 50%
    usleep(3000000); // sleep 3s
    printf("Zoom Range 70%! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_RANGE, 70.0); // zoom 70%
    usleep(3000000); // sleep 3s
    printf("Zoom Range 100%! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_RANGE, 100.0); // zoom 100%
    usleep(3000000); // sleep 3s
    printf("Zoom Range 0%! \n");
    my_payload->setCameraZoom(ZOOM_TYPE_RANGE, 0.0);  // zoom 0%
    usleep(5000000); // sleep 5s
    printf("!--------------------! \n");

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
        printf(" --> Got ack, from command: %.f - result: %.2f\n", param[0], param[1]);
        break;
    }
    default: break;
    }
}