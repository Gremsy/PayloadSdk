/**
 * This sample will show how to perfrom the gimbal auto tune process
 * Only support gimbal's firmware 790.6 or higher
 * 
 * The sequence is:
 * 1. Seding to auto tune command to the gimbal, uses command_long (MAV_CMD_USER_3)
 * 2. Checking the ACK feedback from the gimbal for the process's status
 **/

#include <cstdio>
#include <thread>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>
#include <mav_ros_bridge_msgs/msg/mav_result.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;
using mav_ros_bridge_msgs::msg::MavResult;

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);
void onPayloadStatusChanged(int event, double* param);
void onPayloadParamChanged(int event, char* param_char, double* param);

bool is_exit = false;
bool is_calibration_runing = false;

int main(int argc, char *argv[]){
	printf("Starting Gimbal Auto tune example...\n");
	rclcpp::init(argc, argv); 
    signal(SIGINT, quit_handler); 

	// creat payload object
	my_payload = new PayloadRosInterface();

	// init connection
    my_payload->connect();

	// register callback function
	my_payload->regPayloadStatusChanged(onPayloadStatusChanged);
	my_payload->regPayloadParamChanged(onPayloadParamChanged);

	// Sendding the auto tune command
	is_calibration_runing = false;
	my_payload->sendPayloadGimbalAutoTune(true);

	// waiting the calib process done
	while(!is_exit){
		// do nothing
		usleep(1000000);
	}

	// Loading the params to verify
	printf("Waiting for the gimbal rebooted...20s \n");
	usleep(20000000); // waiting for the gimbal reboot
	printf("Load the Stiffness/Holdstrength values... \n");
	my_payload->getPayloadGimbalSettingByID("STIFF_TILT");
	my_payload->getPayloadGimbalSettingByID("STIFF_ROLL");
	my_payload->getPayloadGimbalSettingByID("STIFF_PAN");
	my_payload->getPayloadGimbalSettingByID("PWR_TILT");
	my_payload->getPayloadGimbalSettingByID("PWR_ROLL");
	my_payload->getPayloadGimbalSettingByID("PWR_PAN");
	usleep(5000000);

	printf("Exit the example! \n");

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
		if(param[0] == MavCmd::MAV_CMD_USER_3){
			// param[0]: command
			// param[1]: result
			// param[2]: progress
			printf("Got PAYLOAD_ACK for command %.2f with status %.2f, progress: %.2f \n", param[0], param[1], param[2]);

			if(param[1] == MavResult::MAV_RESULT_ACCEPTED){
				if(is_calibration_runing){
					printf("The Auto tune done! \n");
					usleep(1000000);

					is_exit= true;
				}
				else{
					is_calibration_runing = true;
					printf("The Auto tune is starting! \n");
				}
			}
			else if(param[1] == MavResult::MAV_RESULT_IN_PROGRESS){
				is_calibration_runing = true;
				printf("The Auto tune is processing...at %.2f% \n", param[2]);
			}
			else if(param[1] == MavResult::MAV_RESULT_FAILED){
				is_calibration_runing = false;
				printf("The Auto tune is FAILED \n");

				is_exit= true;
			}
		}
		break;
	}
	default: break;
	}
}

void onPayloadParamChanged(int event, char* param_char, double* param){
	switch(event){
	case PAYLOAD_CAM_PARAMS:{
		// param[0]: param_index
		// param[1]: value
		printf(" --> Payload_param: %s, value: %.2f \n", param_char, param[1]);
		break;
	}
	case PAYLOAD_GB_PARAMS:{
		// param[0]: param_index
		// param[1]: value
		printf("--> Gimbal_param: index: %.f, id: %s, value: %.f \n", param_char, param[0], param[1]);
		break;
	}
	
	default: break;
	}
}