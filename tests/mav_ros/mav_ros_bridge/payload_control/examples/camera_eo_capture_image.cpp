#include <atomic>
#include <csignal>
#include <cstdio>
#include <unistd.h>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>

#include "payload_ros_interface.hpp"

using mav_ros_bridge_msgs::msg::MavCmd;

typedef enum {
    idle = 0,
    check_storage,
    check_capture_status,
    check_camera_mode,
    change_camera_mode,
    do_capture,
    wait_capture_done,
} capture_sequence_t;

PayloadRosInterface *my_payload = nullptr;

std::atomic<capture_sequence_t> my_capture{idle};
uint8_t image_to_capture = 3; 
std::atomic<bool> capture_done{false}; 


void quit_handler(int sig);
void onPayloadStatusChanged(int event, double *param);

int main(int argc, char *argv[]) {
    printf("Starting EO CaptureImage example...\n");
    rclcpp::init(argc, argv);
    signal(SIGINT, quit_handler);

    // create payload object
    my_payload = new PayloadRosInterface();
    printf("Waiting for payload signal! \n");

    // init connection 
    my_payload->connect();

    // register callback function 
    my_payload->regPayloadStatusChanged(onPayloadStatusChanged);

    // set payload to IMAGE mode for testing
    my_payload->setPayloadCameraMode(CAMERA_MODE_IMAGE);

    my_capture = check_storage;
    while (!capture_done) {
        // to capture image with payload, follow this sequence
        switch (my_capture) {
            case idle: {
                // do nothing;
                break;
            }
            case check_storage: {
                my_payload->getPayloadStorage();
                break;
            }
            case check_capture_status: {
                my_payload->getPayloadCaptureStatus();
                break;
            }
            case check_camera_mode: {
                my_payload->getPayloadCameraMode();
                break;
            }
            case change_camera_mode: {
                my_payload->setPayloadCameraMode(CAMERA_MODE_IMAGE);
                my_capture = check_camera_mode;
                break;
            }
            case do_capture: {
                my_payload->setPayloadCameraCaptureImage();
                my_capture = wait_capture_done;
                break;
            }
            case wait_capture_done: {
                my_payload->getPayloadCaptureStatus();
                break;
            }
            default: break;
        }

        usleep(300000); 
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

void onPayloadStatusChanged(int event, double *param) {
    // printf("%s %d \n", __func__, event);
    switch (event) {
        case PAYLOAD_CAM_CAPTURE_STATUS: {
            // param[0]: image_status
            // param[1]: video_status
            // param[2]: image_count
            // param[3]: recording_time_ms

            if (my_capture == check_capture_status) {
                printf("Got payload capture status: image_status: %.2f, video_status: %.2f \n", param[0], param[1]);

                // if image status is idle, do capture
                if (param[0] == 0) {
                    my_capture = check_camera_mode;
                    printf("   ---> Payload is idle, Check camera mode \n");
                } else {
                    printf("   ---> Payload is busy \n");
                    my_capture = idle;
                }
            } else if (my_capture == wait_capture_done) {
                if (param[0] == 0) {
                    my_capture = check_storage;
                    printf("   ---> Payload is completed capture image, Do next sequence %d\n\n", --image_to_capture);
                    if (image_to_capture == 0) {
                        my_capture   = idle;
                        capture_done = true;
                    }
                } else {
                    printf("   ---> Payload is busy \n");
                }
            }
            break;
        }
        case PAYLOAD_CAM_STORAGE_INFO: {
            // param[0]: total_capacity
            // param[1]: used_capacity
            // param[2]: available_capacity
            // param[3]: status

            if (my_capture == check_storage) {
                printf("Got payload storage info: total: %.2f MB, used: %.2f MB, available: %.2f MB \n", param[0], param[1], param[2]);

                // if payload have enough space, check capture status
                if (param[2] >= 10.0) {
                    my_capture = check_capture_status;
                    printf("   ---> Storage ready, check capture status \n");
                } else {
                    printf("   ---> Payload's storage is not ready \n");
                    my_capture = idle;
                }
            }
            break;
        }
        case PAYLOAD_CAM_SETTINGS: {
            // param[0]: mode_id
            // param[1]: zoomLevel
            // param[2]: focusLevel
            if (my_capture == check_camera_mode) {
                printf("Got camera mode: %.2f \n", param[0]);

                if (param[0] == CAMERA_MODE_IMAGE) {
                    my_capture = do_capture;
                    printf("   ---> Payload in Image mode, do capture image \n");
                } else {
                    my_capture = change_camera_mode;
                    printf("   ---> Payload in Video mode, change camera mode \n");
                }
            }
            break;
        }
        case PAYLOAD_ACK: {
            if (param[0] == MavCmd::MAV_CMD_SET_CAMERA_MODE) {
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