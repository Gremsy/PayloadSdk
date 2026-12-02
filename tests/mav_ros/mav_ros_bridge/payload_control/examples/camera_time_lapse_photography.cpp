#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);

typedef enum{
	idle = 0,
	check_storage,
	check_capture_status,
	check_camera_mode,
	change_camera_mode,
	do_capture,
	image_in_capturing,
	stop_capturing_image,
}capture_sequence_t;

capture_sequence_t my_capture = idle;
float interval = 3.0;
uint8_t time_to_capturing = 12;
std::atomic<bool> record_done{false};

int main(int argc, char *argv[]){
	printf("Starting Timelapse CaptureImage example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler);

	// create payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);
	
	// set payload to video mode for testing
	my_payload->setPayloadCameraMode(CAMERA_MODE_VIDEO);

	my_payload->setPayloadCameraParam("C_V_REC", 1, PARAM_TYPE_UINT32);


	my_capture = check_storage;
	while(rclcpp::ok() && !record_done){
		// to caputre image with payload, follow this sequence
		switch(my_capture){
		case idle:{
			// do nothing;
			break;
		}
		case check_storage:{
			my_payload->getPayloadStorage();
			break;
		}
		case check_capture_status:{
			my_payload->getPayloadCaptureStatus();
			break;
		}
		case check_camera_mode:{
			my_payload->getPayloadCameraMode();
			break;
		}
		case change_camera_mode:{
			my_payload->setPayloadCameraMode(CAMERA_MODE_IMAGE);
			my_capture = check_camera_mode;
			break;
		}
		case do_capture:{
			my_payload->setPayloadCameraCaptureImage(interval);
			printf("Payload is capturing image elapsed time between %.1fs, within %ds, wait... \n", interval, time_to_capturing);
			my_capture = image_in_capturing;
			break;
		}
		case image_in_capturing:{
			printf("Captured ... \n");
			sleep(interval); // interval (s)
			time_to_capturing-=interval;
			if(time_to_capturing <= 0){
				my_capture = stop_capturing_image;
			}
			break;
		}
		case stop_capturing_image:{
			my_payload->setPayloadCameraStopImage();
			my_payload->getPayloadCaptureStatus();
			sleep(3);
			break;
		}
		default: break;
		}

		usleep(300000); // sleep 0.3s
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
	// printf("%s %d \n", __func__, event);
	switch(event){
	case PAYLOAD_CAM_CAPTURE_STATUS:{
		// param[0]: image_status
		// param[1]: video_status
		// param[2]: image_count
		// param[3]: recording_time_ms

		if(my_capture == check_capture_status){
			printf("Got payload capture status: image_status: %.2f, video_status: %.2f \n", param[0], param[1]);

			// if image status is idle, do capture
			if(param[0] == 0 ){
				my_capture = check_camera_mode;
				printf("   ---> Payload is idle, Check camera mode \n");
			}else{
				printf("   ---> Payload is busy \n");
				my_payload->setPayloadCameraStopImage();
				my_capture = idle;
			}
		}else if(my_capture == stop_capturing_image){
			if(param[0] == 0 ){
				my_capture = check_storage;
				printf("   ---> Payload is completed capture image \n");
                my_capture = idle;
                record_done = true;

			}else{
				printf("   ---> Payload is busy \n");
			}
		}
		break;
	}
	case PAYLOAD_CAM_STORAGE_INFO:{
		// param[0]: total_capacity
		// param[1]: used_capacity
		// param[2]: available_capacity
		// param[3]: status

		if(my_capture == check_storage){
			printf("Got payload storage info: total: %.2f MB, used: %.2f MB, available: %.2f MB \n", 
				param[0], param[1], param[2]);

			// if payload have enough space, check capture status
			if(param[2] >= 10.0){
				my_capture = check_capture_status;
				printf("   ---> Storage ready, check capture status \n");
			}else{
				printf("   ---> Payload's storage is not ready \n");
				my_capture = idle;
			}
		}
		break;
	}
	case PAYLOAD_CAM_SETTINGS:{
		// param[0]: mode_id
		// param[1]: zoomLevel
		// param[2]: focusLevel
		if(my_capture == check_camera_mode){
			printf("Got camera mode: %.2f \n", param[0]);

			if(param[0] == CAMERA_MODE_IMAGE){
				my_capture = do_capture;
				printf("   ---> Payload in Image mode, do capture image \n");
			}else{
				my_capture = change_camera_mode;
				printf("   ---> Payload in Video mode, change camera mode \n");
			}
		}
		break;
	}
	case PAYLOAD_ACK:{
		if(param[0] == MavCmd::MAV_CMD_SET_CAMERA_MODE){
			// param[0]: command
			// param[1]: result
			// param[2]: progress
			printf("Got PAYLOAD_ACK for command %.2f with status %.2f, progress: %.2f\n", param[0], param[1], param[2]);
			my_capture = do_capture;
			printf("   ---> Payload in Image mode, do capture image \n");
		}
		break;
	}
	default: break;
	}
}