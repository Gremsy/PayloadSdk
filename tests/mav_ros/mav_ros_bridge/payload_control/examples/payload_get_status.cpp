#include "stdio.h"
#include <iostream>
#include <string>
#include <mutex>

#include "payload_ros_interface.hpp"

PayloadRosInterface* my_payload = nullptr;
bool time_to_exit = false;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);


int main(int argc, char *argv[]){
	printf("Starting get status example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

#if 1
	// set message rate for auto-sending the status
	// the reply from the payload will be DEBUG messages

	my_payload->setParamRate(PARAM_EO_ZOOM_LEVEL, 1000);
	my_payload->setParamRate(PARAM_IR_ZOOM_LEVEL, 1000);


    my_payload->setParamRate(PARAM_LRF_RANGE, 100);
    my_payload->setParamRate(PARAM_LRF_OFSET_X, 100);
    my_payload->setParamRate(PARAM_LRF_OFSET_Y, 100);

    my_payload->setParamRate(PARAM_TARGET_COOR_LON, 1000);
    my_payload->setParamRate(PARAM_TARGET_COOR_LAT, 1000);
    my_payload->setParamRate(PARAM_TARGET_COOR_ALT, 1000);

    my_payload->setParamRate(PARAM_CAM_VIEW_MODE, 1000);
    my_payload->setParamRate(PARAM_CAM_REC_SOURCE, 1000);
    my_payload->setParamRate(PARAM_CAM_IR_TYPE, 1000);
    my_payload->setParamRate(PARAM_CAM_IR_PALETTE_ID, 1000);
    
    my_payload->setParamRate(PARAM_GIMBAL_MODE, 1000);

    my_payload->setParamRate(PARAM_PAYLOAD_GPS_LON, 1000);
    my_payload->setParamRate(PARAM_PAYLOAD_GPS_LAT, 1000);
    my_payload->setParamRate(PARAM_PAYLOAD_GPS_ALT, 1000);

    my_payload->setParamRate(PARAM_CAM_IR_FFC_MODE, 1000);

    my_payload->setParamRate(PARAM_IR_TEMP_MAX, 1000);
    my_payload->setParamRate(PARAM_IR_TEMP_MIN, 1000);
    my_payload->setParamRate(PARAM_IR_TEMP_MEAN, 1000);

#else
	// request the param one-by-one
	// the reply from the payload will be PARAM_VALUE 
	for (int i =0; i < PARAM_COUNT; i++){
		my_payload->requestParamValue(i);
		usleep(100000);
	}
#endif

	while(rclcpp::ok() && !time_to_exit){

		usleep(10000);
	}

    
	return 0;
}

void quit_handler(int sig) {
    (void)sig;
    printf("\nTERMINATING AT USER REQUEST \n\n");

    _exit(0);
}
  
void onPayloadStatusChanged(int event, double* param){
	// return;
	switch(event){
	case PAYLOAD_GB_ATTITUDE:{
		// param[0]: pitch
		// param[1]: roll
		// param[2]: yaw

		// printf("Pich: %.2f - Roll: %.2f - Yaw: %.2f", param[0], param[1], param[2]);
		break;
	}
	case PAYLOAD_PARAMS:{
		// param[0]: param index
		// param[1]: value
		if(param[0] == PARAM_EO_ZOOM_LEVEL){
			printf("Payload EO_ZOOM_LEVEL: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_IR_ZOOM_LEVEL){
			printf("Payload IR_ZOOM_LEVEL: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_LRF_RANGE){
			printf("Payload LRF_RANGE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_LRF_OFSET_X){
			printf("Payload PARAM_LRF_OFSET_X: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_LRF_OFSET_Y){
			printf("Payload PARAM_LRF_OFSET_Y: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_TARGET_COOR_LON){
			printf("Payload PARAM_TARGET_COOR_LON: %.6f \n", param[1]);
		}
		else if(param[0] == PARAM_TARGET_COOR_LAT){
			printf("Payload PARAM_TARGET_COOR_LAT: %.6f \n", param[1]);
		}
		else if(param[0] == PARAM_TARGET_COOR_ALT){
			printf("Payload PARAM_TARGET_COOR_ALT: %.6f \n", param[1]);
		}

		else if(param[0] == PARAM_PAYLOAD_GPS_LON){
			printf("Payload PARAM_PAYLOAD_GPS_LON: %.6f \n", param[1]);
		}
		else if(param[0] == PARAM_PAYLOAD_GPS_LAT){
			printf("Payload PARAM_PAYLOAD_GPS_LAT: %.6f \n", param[1]);
		}
		else if(param[0] == PARAM_PAYLOAD_GPS_ALT){
			printf("Payload PARAM_PAYLOAD_GPS_ALT: %.6f \n", param[1]);
		}

		else if(param[0] == PARAM_CAM_VIEW_MODE){
			printf("Payload PARAM_CAM_VIEW_MODE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_CAM_REC_SOURCE){
			printf("Payload PARAM_CAM_REC_SOURCE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_CAM_IR_TYPE){
			printf("Payload PARAM_CAM_IR_TYPE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_CAM_IR_PALETTE_ID){
			printf("Payload PARAM_CAM_IR_PALETTE_ID: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_CAM_IR_FFC_MODE){
			printf("Payload PARAM_CAM_IR_FFC_MODE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_GIMBAL_MODE){
			printf("Payload PARAM_GIMBAL_MODE: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_IR_TEMP_MAX){
			printf("Payload PARAM_IR_TEMP_MAX: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_IR_TEMP_MIN){
			printf("Payload PARAM_IR_TEMP_MIN: %.2f \n", param[1]);
		}
		else if(param[0] == PARAM_IR_TEMP_MEAN){
			printf("Payload PARAM_IR_TEMP_MEAN: %.2f \n", param[1]);
		}
		break;
	}
	default: break;
	}
}