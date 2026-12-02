#include <csignal>
#include <cstdio>
#include <unistd.h>

#include "payload_ros_interface.hpp"

PayloadRosInterface *my_payload = nullptr;

void quit_handler(int sig);

int main(int argc, char *argv[]) {
    printf("Starting IR Set Palette example...\n");
    rclcpp::init(argc, argv);
    signal(SIGINT, quit_handler); 

    // create payload object
    my_payload = new PayloadRosInterface();

    // init connection
    my_payload->connect();

    printf("[IR] Forcing view source to IR...\n");
    my_payload->setPayloadCameraParam("C_SOURCE", 2, PARAM_TYPE_UINT32);
    usleep(1000000);

    printf("Starting set palete example...\n");
    my_payload->setPayloadCameraParam("C_T_PALETTE", 0, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: WhiteHot         |       G1: WhiteHot\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 1, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: BlackHot         |       G1: Fulgurite\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 2, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Rainbow          |       G1: IronRed\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 3, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: RainbowHC        |       G1: HotIron\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 4, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Ironbow          |       G1: Medical\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 5, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Lava             |       G1: Arctic\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 6, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Arctic           |       G1: Rainbow1\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 7, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Globow           |       G1: Rainbow2\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 8, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Gradedfire       |       G1: Tint\n");
    usleep(2000000); // sleep 2s
    my_payload->setPayloadCameraParam("C_T_PALETTE", 9, PARAM_TYPE_UINT32);
    printf(" --> SET:      F1: Hottest          |       G1: BlackHot\n");
    usleep(300000); 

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