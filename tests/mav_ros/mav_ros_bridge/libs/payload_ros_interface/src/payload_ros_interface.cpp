#include "payload_ros_interface.hpp"

#include <chrono>
#include <functional>
#include <vector>

#include <mav_ros_bridge_msgs/msg/mav_cmd.hpp>
#include <mav_ros_bridge_msgs/msg/mav_result.hpp>

using msg::MavCmd;
using msg::MavResult;
using std::placeholders::_1;

namespace {
struct {
    const uint8_t index;
    const char *id;
    float value;
    uint16_t msg_rate; // in ms
    uint16_t tick_ms;
} payloadParams[PARAM_COUNT] = {
    {PARAM_EO_ZOOM_LEVEL,   "EO_ZOOM", 0, 0, 0},
    {PARAM_IR_ZOOM_LEVEL,   "IR_ZOOM", 0, 0, 0},
    {PARAM_LRF_RANGE,       "LRF_RANGE", 0, 0, 0},
    {PARAM_TRACK_POS_X,     "TRK_POS_X", 0, 0, 0},
    {PARAM_TRACK_POS_Y,     "TRK_POS_Y", 0, 0, 0},
    {PARAM_TRACK_POS_W,     "TRK_POS_W", 0, 0, 0},
    {PARAM_TRACK_POS_H,     "TRK_POS_H", 0, 0, 0},
    {PARAM_TRACK_STATUS,    "TRK_STATUS", 0, 0, 0},
    {PARAM_LRF_OFSET_X,     "LRF_OFFSET_X", 0, 0, 0},
    {PARAM_LRF_OFSET_Y,     "LRF_OFFSET_Y", 0, 0, 0},
    {PARAM_TARGET_COOR_LON, "TARGET_LON", 0, 0, 0},
    {PARAM_TARGET_COOR_LAT, "TARGET_LAT", 0, 0, 0},
    {PARAM_TARGET_COOR_ALT, "TARGET_ALT", 0, 0, 0},
    {PARAM_PAYLOAD_GPS_LON, "PAY_LON", 0, 0, 0},
    {PARAM_PAYLOAD_GPS_LAT, "PAY_LAT", 0, 0, 0},
    {PARAM_PAYLOAD_GPS_ALT, "PAY_ALT", 0, 0, 0},
    {PARAM_PAYLOAD_APP_VER_X, "APP_VER_X", 0, 0, 0},
    {PARAM_PAYLOAD_APP_VER_Y, "APP_VER_Y", 0, 0, 0},
    {PARAM_PAYLOAD_APP_VER_Z, "APP_VER_Z", 0, 0, 0},
    {PARAM_CAM_VIEW_MODE,       "VIEW_MODE", 0, 0, 0},
    {PARAM_CAM_REC_SOURCE,      "REC_SRC", 0, 0, 0},
    {PARAM_CAM_IR_TYPE,         "IR_TYPE", 0, 0, 0},
    {PARAM_CAM_IR_PALETTE_ID,   "PALETTE_ID", 0, 0, 0},
    {PARAM_CAM_IR_FFC_MODE,     "FFC_MODE", 0, 0, 0},
    {PARAM_GIMBAL_MODE,         "GB_MODE", 0, 0, 0},

    {PARAM_IR_TEMP_MAX,         "IR_TEMP_MAX", 0, 0, 0},
    {PARAM_IR_TEMP_MIN,         "IR_TEMP_MIN", 0, 0, 0},
    {PARAM_IR_TEMP_MEAN,         "IR_TEMP_MEAN", 0, 0, 0},
};

constexpr int PRINT_PERIOD_MS = 1000; 
} // namespace

rclcpp::QoS PayloadRosInterface::latched(size_t depth) {
    return rclcpp::QoS(depth).transient_local().reliable();
}

PayloadRosInterface::PayloadRosInterface(const std::string &ns) {
    node = std::make_shared<rclcpp::Node>("payload_ros_interface", ns);

    // ---------------- Publishers ----------------
    command_pub             = node->create_publisher<msg::CommandLong>("command/long", 100); 
    gimbal_set_attitude_pub = node->create_publisher<msg::GimbalDeviceSetAttitude>("gimbal/device_set_attitude", 10);
    global_position_pub     = node->create_publisher<msg::GlobalPositionInt>("position/global_position_int", 10);
    gps_raw_pub             = node->create_publisher<msg::GpsRawInt>("position/gps_raw_int", 10);
    system_time_pub         = node->create_publisher<msg::SystemTime>("system_time", 10);
    param_read_pub          = node->create_publisher<msg::ParamRequestRead>("param/request_read", 10);
    param_list_pub          = node->create_publisher<msg::ParamRequestList>("param/request_list", 10);
    param_set_pub           = node->create_publisher<msg::ParamSet>("param/set", 10);
    param_ext_read_pub      = node->create_publisher<msg::ParamExtRequestRead>("param/ext_request_read", 10);
    param_ext_list_pub      = node->create_publisher<msg::ParamExtRequestList>("param/ext_request_list", 10);
    param_ext_set_pub       = node->create_publisher<msg::ParamExtSet>("param/ext_set", 10);

    // ---------------- Subscribers ----------------
    device_ids_sub  = node->create_subscription<msg::DeviceIds>("device_ids", latched(), std::bind(&PayloadRosInterface::onDeviceIds, this, _1));
    command_ack_sub = node->create_subscription<msg::CommandAck>("command/ack", 100, std::bind(&PayloadRosInterface::onCommandAck, this, _1));

    // Gimbal
    attitude_sub = node->create_subscription<msg::GimbalDeviceAttitudeStatus>("gimbal/device_attitude_status", 10, std::bind(&PayloadRosInterface::onGimbalAttitude, this, _1));
    mount_sub    = node->create_subscription<msg::MountOrientation>("gimbal/mount_orientation", 10, std::bind(&PayloadRosInterface::onMountOrientation, this, _1));

    // Camera
    information_sub = node->create_subscription<msg::CameraInformation>("camera/information", 10, std::bind(&PayloadRosInterface::onCameraInformation, this, _1));
    settings_sub    = node->create_subscription<msg::CameraSettings>("camera/settings", 10, std::bind(&PayloadRosInterface::onCameraSettings, this, _1));
    storage_sub     = node->create_subscription<msg::StorageInformation>("camera/storage_information", 10, std::bind(&PayloadRosInterface::onStorageInformation, this, _1));
    capture_sub     = node->create_subscription<msg::CameraCaptureStatus>("camera/capture_status", 10, std::bind(&PayloadRosInterface::onCameraCaptureStatus, this, _1));
    fov_sub         = node->create_subscription<msg::CameraFovStatus>("camera/fov_status", 10, std::bind(&PayloadRosInterface::onCameraFovStatus, this, _1));
    video_stream_sub =
        node->create_subscription<msg::VideoStreamInformation>("camera/video_stream_information", 10, std::bind(&PayloadRosInterface::onVideoStreamInformation, this, _1));

    // Param
    param_value_sub     = node->create_subscription<msg::ParamValue>("param/value", 100, std::bind(&PayloadRosInterface::onParamValue, this, _1));
    param_ext_value_sub = node->create_subscription<msg::ParamExtValue>("param/ext_value", 100, std::bind(&PayloadRosInterface::onParamExtValue, this, _1));
    param_ext_ack_sub   = node->create_subscription<msg::ParamExtAck>("param/ext_ack", 10, std::bind(&PayloadRosInterface::onParamExtAck, this, _1));

    // Status
    statustext_sub   = node->create_subscription<msg::Statustext>("status/statustext", 50, std::bind(&PayloadRosInterface::onStatustext, this, _1));
    debug_sub        = node->create_subscription<msg::Debug>("status/debug", 50, std::bind(&PayloadRosInterface::onDebug, this, _1));
    component_sub    = node->create_subscription<msg::ComponentInformationBasic>("status/component_information_basic", 10,
                                                                                 std::bind(&PayloadRosInterface::onComponentInformationBasic, this, _1));
    distance_sub     = node->create_subscription<msg::DistanceSensor>("status/distance_sensor", 10, std::bind(&PayloadRosInterface::onDistanceSensor, this, _1));
    v2_extension_sub = node->create_subscription<msg::V2Extension>("status/v2_extension", 50, std::bind(&PayloadRosInterface::onV2Extension, this, _1));
}

PayloadRosInterface::~PayloadRosInterface() {
    disconnect();
}

void PayloadRosInterface::regPayloadInfoChanged(payload_info_callback_t func) {
    __notifyPayloadInfoChanged = func;
}

void PayloadRosInterface::regPayloadStatusChanged(payload_status_callback_t func) {
    __notifyPayloadStatusChanged = func;
}

void PayloadRosInterface::regPayloadParamChanged(payload_param_callback_t func) {
    __notifyPayloadParamChanged = func;
}

void PayloadRosInterface::regPayloadStreamChanged(payload_streamInfo_callback_t func) {
    __notifyPayloadStreamChanged = func;
}

void PayloadRosInterface::regPayloadRecordInfoChanged(payload_recordInfo_callback_t func) {
    __notifyPayloadRecordChanged = func;
}

void PayloadRosInterface::regPayloadDetectionChanged(payload_detection_callback_t func) {
    __notifyPayloadDetectionChanged = func;
}

// ======================================================================
//  Connect
// ======================================================================
bool PayloadRosInterface::connect() {
    if (!spin_thread.joinable()) {
        executor.add_node(node);
        spin_thread = std::thread([this]() { executor.spin(); });
    }

    std::unique_lock<std::mutex> lock(ids_mutex);
    RCLCPP_INFO(node->get_logger(), "Waiting for connect...");
    while (!(device_ids_received && device_ids.payload_found)) {
        if (!rclcpp::ok()) return false; 
        ids_cv.wait_for(lock, std::chrono::milliseconds(100));
    }
    lock.unlock();

    const std::vector<rclcpp::PublisherBase::SharedPtr> publishers = {command_pub,        gimbal_set_attitude_pub, global_position_pub, gps_raw_pub,
                                                                      system_time_pub,    param_read_pub,          param_list_pub,      param_set_pub,
                                                                      param_ext_read_pub, param_ext_list_pub,      param_ext_set_pub};
    
    auto bridge_subscribed = [&publishers]() {
        for (const auto &publisher : publishers) {
            if (publisher->get_subscription_count() == 0) return false;
        }
        return true;
    };
    for (int i = 0; i < 20 && !bridge_subscribed(); i++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    requestMessageStreamInterval();

    const msg::DeviceIds ids = getDeviceIds();
        RCLCPP_INFO(node->get_logger(), "Connected: payload (system_id=%u, component_id=%u), gimbal (system_id=%u, component_id=%u), camera (system_id=%u, component_id=%u)",
                ids.payload_system_id, ids.payload_component_id, ids.gimbal_system_id, ids.gimbal_component_id, ids.camera_system_id, ids.camera_component_id);
    return true;
}

void PayloadRosInterface::disconnect() {
    if (spin_thread.joinable()) {
        executor.cancel(); 
        spin_thread.join();
        executor.remove_node(node);
    }
}

msg::DeviceIds PayloadRosInterface::getDeviceIds() {
    std::lock_guard<std::mutex> lock(ids_mutex);
    return device_ids;
}

// ======================================================================
//  Camera
// ======================================================================
void PayloadRosInterface::setPayloadCameraParam(char param_id[], uint32_t param_value, uint8_t param_type) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamExtSet data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.param_id         = param_id;
    data.param_type       = param_type;
    std::memcpy(data.param_value.data(), &param_value, sizeof(param_value));

    sendParamExtSet(data);
}

void PayloadRosInterface::getPayloadCameraSettingList() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamExtRequestList data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;

    sendParamExtRequestList(data);
}

void PayloadRosInterface::getPayloadCameraSettingByID(char *ID) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamExtRequestRead data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.param_id         = ID;
    data.param_index      = -1;

    sendParamExtRequestRead(data);
}

void PayloadRosInterface::getPayloadCameraSettingByIndex(uint8_t idx) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamExtRequestRead data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.param_id         = "";
    data.param_index      = idx;

    sendParamExtRequestRead(data);
}

void PayloadRosInterface::getPayloadStorage() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_STORAGE_INFORMATION;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadCaptureStatus() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_CAMERA_CAPTURE_STATUS;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadCameraMode() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_CAMERA_SETTINGS;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadCameraInformation() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_CAMERA_INFORMATION;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadCameraStreamingInformation(uint32_t stream_id) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION;
    data.param1           = static_cast<float>(stream_id);
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadComponentBasicInformation() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_MESSAGE;
    data.param1           = 396;                            // MAVLINK_MSG_ID_COMPONENT_INFORMATION_BASIC
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraMode(CAMERA_MODE mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_SET_CAMERA_MODE;
    data.param2           = static_cast<float>(mode);
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraCaptureImage(float interval_s) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_IMAGE_START_CAPTURE;
    data.param2           = interval_s;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraStopImage() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_IMAGE_STOP_CAPTURE;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraRecordVideoStart() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_VIDEO_START_CAPTURE;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraRecordVideoStop() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraFFCMode(uint8_t mode) {
    if(mode < 0 || mode >= FFC_MODE_END) return;

    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 2;
    data.param2           = 6;
    data.param3           = mode;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadCameraFFCMode(uint8_t &mode) {
    
}

void PayloadRosInterface::setPayloadCameraFFCTrigg() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 2;
    data.param2           = 7;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadCameraWBOnePushTrigg() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 2;
    data.param2           = 8;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadStreamBitrate(uint32_t cam_id, uint32_t bitrate) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 2;
    data.param3           = static_cast<float>(cam_id);
    data.param4           = 0;
    data.param5           = static_cast<float>(bitrate);
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadStreamResolution(uint32_t cam_id, uint32_t resolution_lv) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 2;
    data.param3           = static_cast<float>(cam_id);
    data.param4           = 1;
    data.param5           = static_cast<float>(resolution_lv);
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadStreamProfile(uint32_t cam_id, uint32_t enc_profile) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 2;
    data.param3           = static_cast<float>(cam_id);
    data.param4           = 2;
    data.param5           = static_cast<float>(enc_profile);
    data.confirmation     = 1;

    sendCommand(data);
}


uint32_t PayloadRosInterface::getPayloadStreamBitrate() {
    getPayloadCameraStreamingInformation();
    return 0;
}


void PayloadRosInterface::setCameraExtSettings_SpotAE_Display(uint8_t mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 5;
    data.param3           = 0;
    data.param4           = mode;
    data.confirmation     = 1;

    sendCommand(data);
}



void PayloadRosInterface::setCameraExtSettings_SpotAE_Mode(uint8_t mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 5;
    data.param3           = 1;
    data.param4           = mode;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setCameraExtSettings_SpotAE_Position(uint8_t x, uint8_t y, uint8_t w, uint8_t h) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 5;
    data.param3           = 2;
    data.param4           = x;
    data.param5           = y;
    data.param6           = w;
    data.param7           = h;
    data.confirmation     = 1;

    sendCommand(data);
}


void PayloadRosInterface::getPayloadCameraFOVStatus(camera_type_t cam_type) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_REQUEST_MESSAGE;
    data.param1           = 271;                            // MAVLINK_MSG_ID_CAMERA_FOV_STATUS
    data.param2           = static_cast<float>(cam_type);
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setCameraZoom(float zoomType, float zoomValue) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_SET_CAMERA_ZOOM;
    data.param1           = zoomType;
    data.param2           = zoomValue;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setCameraZoomTarget(float target_level) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 2;
    data.param2           = 0;
    data.param3           = PAYLOADSDK_ZOOM_POS;
    data.param4           = target_level;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setCameraFocus(float focusType, float focusValue) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.camera_system_id;
    data.target_component = ids.camera_component_id;
    data.command          = MavCmd::MAV_CMD_SET_CAMERA_FOCUS;
    data.param1           = focusType;
    data.param2           = focusValue;
    data.confirmation     = 1;

    sendCommand(data);
}

// ======================================================================
//  Gimbal
// ======================================================================
void PayloadRosInterface::setPayloadGimbalParamByID(char *param_id, float param_value) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamSet data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.param_id         = param_id;
    data.param_value      = param_value;

    sendParamSet(data);
}

void PayloadRosInterface::sendPayloadGimbalCalibGyro() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = 42503;          // 42503 is MAV_CMD_GIMBAL_REQUEST_AXIS_CALIBRATION | enum MAV_CMD in ardupilotmega.h 
    data.param7           = 1;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::sendPayloadGimbalCalibAccel() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = 42503;          // 42503 enum MAV_CMD in ardupilotmega.h 
    data.param7           = 2;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::sendPayloadGimbalCalibMotor() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = MavCmd::MAV_CMD_DO_SET_HOME;
    data.param7           = 1;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::sendPayloadGimbalSearchHome() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = MavCmd::MAV_CMD_DO_SET_HOME;
    data.param7           = 2;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::sendPayloadGimbalAutoTune(bool status) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = MavCmd::MAV_CMD_USER_3;
    data.param7           = status ? 1.0f : 0.0f;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::getPayloadGimbalSettingList() {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamRequestList data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;

    sendParamRequestList(data);
}

void PayloadRosInterface::getPayloadGimbalSettingByID(char *ID) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamRequestRead data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.param_id         = ID;
    data.param_index      = -1;

    sendParamRequestRead(data);
}

void PayloadRosInterface::getPayloadGimbalSettingByIndex(uint8_t idx) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamRequestRead data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.param_id         = "";
    data.param_index      = idx;

    sendParamRequestRead(data);
}

void PayloadRosInterface::setGimbalSpeed(float spd_pitch, float spd_roll, float spd_yaw, input_mode_t mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::GimbalDeviceSetAttitude data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.flags            = current_gb_device_flags; 

    if (mode == INPUT_ANGLE) {
        if (spd_yaw > 180.f || spd_yaw < -180.f) {
            RCLCPP_ERROR(node->get_logger(), "ERROR: Gimbal Protocol V2 only supports yaw axis from -180 degrees to 180 degrees!");
            return;
        }
        if (spd_roll > 180.f || spd_roll < -180.f) {
            RCLCPP_ERROR(node->get_logger(), "ERROR: Gimbal Protocol V2 only supports roll axis from -180 degrees to 180 degrees!");
            return;
        }
        if (spd_pitch > 90.f || spd_pitch < -90.f) {
            RCLCPP_ERROR(node->get_logger(), "ERROR: Gimbal Protocol V2 only supports pitch axis from -90 degrees to 90 degrees!");
            return;
        }
        data.q                  = euler_to_quaternion(to_rad(spd_roll), to_rad(spd_pitch), to_rad(spd_yaw));
        data.angular_velocity_x = NaN;
        data.angular_velocity_y = NaN;
        data.angular_velocity_z = NaN;
    } else {
        data.angular_velocity_x = to_rad(spd_roll);
        data.angular_velocity_y = to_rad(spd_pitch);
        data.angular_velocity_z = to_rad(spd_yaw);
        data.q                  = {NaN, NaN, NaN, NaN};
    }

    sendGimbalDeviceSetAttitude(data);
}

uint16_t PayloadRosInterface::getGimbalDeviceStatusFlags() {
    return current_gb_device_flags;
}

void PayloadRosInterface::setGimbalMode(uint16_t mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::GimbalDeviceSetAttitude data;
    data.target_system      = ids.gimbal_system_id;
    data.target_component   = ids.gimbal_component_id;
    data.flags              = mode;
    data.angular_velocity_x = 0;
    data.angular_velocity_y = 0;
    data.angular_velocity_z = 0;
    data.q                  = {NaN, NaN, NaN, NaN};

    sendGimbalDeviceSetAttitude(data);
}

void PayloadRosInterface::setGimbalMove_MAVLinkV1(float pitch, float roll, float yaw, input_mode_t mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.gimbal_system_id;
    data.target_component = ids.gimbal_component_id;
    data.command          = MavCmd::MAV_CMD_DO_MOUNT_CONTROL;
    data.param1           = pitch;
    data.param2           = roll;
    data.param3           = yaw;
    data.param6           = static_cast<float>(mode);
    data.param7           = 2;              // MAV_MOUNT_MODE_MAVLINK_TARGETING in enum MAV_MOUNT_MODE (common.h)
    data.confirmation     = 1;

    sendCommand(data);
}

// ======================================================================
//  App payload
// ======================================================================
void PayloadRosInterface::setPayloadStandbyMode(bool mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 3;
    data.param3           = 0;
    data.param4           = mode ? 1.0f : 0.0f;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadRestartApps(uint8_t app_id) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 4;
    data.param3           = app_id;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadTriggerAdvanceFeatures(uint8_t feat_id, bool opt) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 6;
    data.param3           = feat_id;
    data.param4           = opt ? 1.0f : 0.0f;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadObjectTrackingMode(float mode) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 0;
    data.param3           = 0;
    data.param4           = mode;
    data.confirmation     = 1;

    sendCommand(data);
}

void PayloadRosInterface::setPayloadObjectTrackingPosition(float pos_x, float pos_y, float width, float height) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_USER_4;
    data.param1           = 4;
    data.param2           = 0;
    data.param3           = 1;
    data.param4           = pos_x;
    data.param5           = pos_y;
    data.param6           = width;
    data.param7           = height;
    data.confirmation     = 1;

    sendCommand(data);
}


void PayloadRosInterface::requestParamValue(uint8_t pIndex) {
    if (pIndex >= PARAM_COUNT) {
        return;
    }
    const msg::DeviceIds ids = getDeviceIds();

    msg::ParamRequestRead data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.param_index      = pIndex;
    data.param_id         = payloadParams[pIndex].id;

    sendParamRequestRead(data);
}

void PayloadRosInterface::setParamRate(int pIndex, uint16_t time_ms) {
    if (pIndex < 0 || pIndex >= static_cast<int>(PARAM_COUNT)) {
        return;
    }
    payloadParams[pIndex].msg_rate = time_ms;
    sendPayloadRequestStreamRate(pIndex, time_ms);
}

void PayloadRosInterface::requestMessageStreamInterval() {
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        if (payloadParams[i].msg_rate >= 0) {
            sendPayloadRequestStreamRate(static_cast<int>(i), static_cast<uint16_t>(payloadParams[i].msg_rate));
        }
    }
}

void PayloadRosInterface::sendPayloadRequestStreamRate(int index, uint16_t time_ms) {
    const msg::DeviceIds ids = getDeviceIds();

    msg::CommandLong data;
    data.target_system    = ids.payload_system_id;
    data.target_component = ids.payload_component_id;
    data.command          = MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL;
    data.param1           = static_cast<float>(index);             
    data.param2           = static_cast<float>(time_ms) * 1000.0f; // interval
    data.param7           = 1;                                     // Response to requestor

    sendCommand(data);
}

void PayloadRosInterface::sendPayloadGPSPosition(const msg::GlobalPositionInt &data) {
    global_position_pub->publish(data);
}

void PayloadRosInterface::sendPayloadGPSRawInt(const msg::GpsRawInt &data) {
    gps_raw_pub->publish(data);
}

void PayloadRosInterface::sendPayloadSystemTime(const msg::SystemTime &data) {
    system_time_pub->publish(data);
}



void PayloadRosInterface::sendCommand(const msg::CommandLong &data) {
    command_pub->publish(data);
}

void PayloadRosInterface::sendGimbalDeviceSetAttitude(const msg::GimbalDeviceSetAttitude &data) {
    gimbal_set_attitude_pub->publish(data);
}

void PayloadRosInterface::sendParamRequestRead(const msg::ParamRequestRead &data) {
    param_read_pub->publish(data);
}

void PayloadRosInterface::sendParamRequestList(const msg::ParamRequestList &data) {
    param_list_pub->publish(data);
}

void PayloadRosInterface::sendParamSet(const msg::ParamSet &data) {
    param_set_pub->publish(data);
}

void PayloadRosInterface::sendParamExtRequestRead(const msg::ParamExtRequestRead &data) {
    param_ext_read_pub->publish(data);
}

void PayloadRosInterface::sendParamExtRequestList(const msg::ParamExtRequestList &data) {
    param_ext_list_pub->publish(data);
}

void PayloadRosInterface::sendParamExtSet(const msg::ParamExtSet &data) {
    param_ext_set_pub->publish(data);
}



void PayloadRosInterface::onDeviceIds(const msg::DeviceIds &data) {
    {
        std::lock_guard<std::mutex> lock(ids_mutex);
        device_ids          = data;
        device_ids_received = true;
    }
    ids_cv.notify_all();
}

void PayloadRosInterface::onCommandAck(const msg::CommandAck &data) {
    const char *result = data.result == MavResult::MAV_RESULT_ACCEPTED ? "ACCEPTED" : "KHONG ACCEPTED";
    // RCLCPP_INFO(node->get_logger(), "[command/ack] lenh %u: %s (result=%u, tu %u/%u)", data.command, result, data.result, data.sysid, data.compid);

    if(__notifyPayloadStatusChanged != NULL){
        double params[3] = {data.command, data.result, data.progress};
        __notifyPayloadStatusChanged(PAYLOAD_ACK, params);
    }
}

void PayloadRosInterface::onGimbalAttitude(const msg::GimbalDeviceAttitudeStatus &data) {
    // Save the current attitude flag 
    current_gb_device_flags = data.flags; 

    if(__notifyPayloadParamChanged != NULL){
        double param[6];
        char param_mode[16];
        float roll, pitch, yaw;
        quaternion_to_euler(data.q, roll, pitch, yaw);

        param[0] = to_deg(pitch);
        param[1] = to_deg(roll);
        param[2] = to_deg(yaw);
        param[3] = data.angular_velocity_x;
        param[4] = data.angular_velocity_y;
        param[5] = data.angular_velocity_z;

        if(current_gb_device_flags & GIMBAL_DEVICE_FLAGS_YAW_LOCK){
            strcpy(param_mode, "LOCK_MODE");
        }
        else if(current_gb_device_flags & GIMBAL_DEVICE_FLAGS_RETRACT){
            strcpy(param_mode, "OFF_MODE");
        }
        else if(current_gb_device_flags & GIMBAL_DEVICE_FLAGS_NEUTRAL){
            strcpy(param_mode, "RESET_MODE");
        }
        else if(current_gb_device_flags & 0x4000){
            strcpy(param_mode, "MAPPING_MODE");
        }
        else {   
            strcpy(param_mode, "FOLLOW_MODE");
        }            
        __notifyPayloadParamChanged(PAYLOAD_GB_ATTITUDE, param_mode, (double *)param);
    }
}

void PayloadRosInterface::onMountOrientation(const msg::MountOrientation &data) {
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[gimbal/mount_orientation] roll=%.1f pitch=%.1f yaw=%.1f yaw_absolute=%.1f (do)", data.roll,
    //                      data.pitch, data.yaw, data.yaw_absolute);
    
    if(__notifyPayloadStatusChanged != NULL){
        double pitch_ = data.pitch;
        double roll_ = data.roll;

        bool _is_lock_mode = (current_gb_device_flags & GIMBAL_DEVICE_FLAGS_YAW_LOCK) ? true : false;
        double yaw_ = (_is_lock_mode) ? data.yaw_absolute : data.yaw;

        double params[3] = {pitch_, roll_, yaw_};
        __notifyPayloadStatusChanged(PAYLOAD_GB_ATTITUDE, params);
    }
}

void PayloadRosInterface::onCameraInformation(const msg::CameraInformation &data) {
    // RCLCPP_INFO(node->get_logger(), "[camera/information] %s %s, firmware=0x%08x, resolution=%ux%u, flags=0x%x", bytes_to_string(data.vendor_name).c_str(),
    //             bytes_to_string(data.model_name).c_str(), data.firmware_version, data.resolution_h, data.resolution_v, data.flags);
    
    if(__notifyPayloadStatusChanged != NULL){
        double params[1] = {data.flags};
        __notifyPayloadStatusChanged(PAYLOAD_CAM_INFO, params);
    }
}

void PayloadRosInterface::onCameraSettings(const msg::CameraSettings &data) {
    // RCLCPP_INFO(node->get_logger(), "[camera/settings] mode_id=%u zoom_level=%.1f focus_level=%.1f", data.mode_id, data.zoom_level, data.focus_level);
    if(__notifyPayloadStatusChanged != NULL){
        double params[3] = {data.mode_id, data.zoom_level, data.focus_level};
        __notifyPayloadStatusChanged(PAYLOAD_CAM_SETTINGS, params);
    }
}

void PayloadRosInterface::onStorageInformation(const msg::StorageInformation &data) {
    // RCLCPP_INFO(node->get_logger(), "[camera/storage_information] #%u/%u %s status=%u total=%.0f used=%.0f available=%.0f (MiB)", data.storage_id, data.storage_count,
    //             data.name.c_str(), data.status, data.total_capacity, data.used_capacity, data.available_capacity);
    
    if(__notifyPayloadStatusChanged != NULL){
        double params[4] = {data.total_capacity, data.used_capacity, data.available_capacity, data.status};
        __notifyPayloadStatusChanged(PAYLOAD_CAM_STORAGE_INFO, params);
    }
}

void PayloadRosInterface::onCameraCaptureStatus(const msg::CameraCaptureStatus &data) {
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[camera/capture_status] image_status=%u video_status=%u image_count=%d recording_time=%u ms",
    //                      data.image_status, data.video_status, data.image_count, data.recording_time_ms);
    
    if(__notifyPayloadStatusChanged != NULL){
        double params[4] = {data.image_status, data.video_status, data.image_count, data.recording_time_ms};
        __notifyPayloadStatusChanged(PAYLOAD_CAM_CAPTURE_STATUS, params);
    }
}

void PayloadRosInterface::onVideoStreamInformation(const msg::VideoStreamInformation &data) {
    // RCLCPP_INFO(node->get_logger(), "[camera/video_stream_information] #%u/%u %s %ux%u %.0f fps, uri=%s", data.stream_id, data.count, data.name.c_str(), data.resolution_h,
    //             data.resolution_v, data.framerate, data.uri.c_str());
    
    if(__notifyPayloadStreamChanged != NULL){
        double params[5] = {
            static_cast<double>(data.type),
            static_cast<double>(data.resolution_v),
            static_cast<double>(data.resolution_h),
            static_cast<double>(data.bitrate),
            static_cast<double>(data.stream_id)
        };
        char uri[161] = {};                           
        std::strncpy(uri, data.uri.c_str(), sizeof(uri) - 1);

        __notifyPayloadStreamChanged(PAYLOAD_CAM_STREAMINFO, uri, params);
    }
}

void PayloadRosInterface::onCameraFovStatus(const msg::CameraFovStatus &data) {
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[camera/fov_status] camera lat=%d lon=%d, image lat=%d lon=%d, hfov=%.1f vfov=%.1f",
    //                      data.lat_camera, data.lon_camera, data.lat_image, data.lon_image, data.hfov, data.vfov);
    
    if(__notifyPayloadStatusChanged != NULL){
        double params[3] = {data.camera_device_id, data.hfov, data.vfov};
        __notifyPayloadStatusChanged(PAYLOAD_PARAM_CAM_FOV_STATUS, params);
    }
}

void PayloadRosInterface::onParamValue(const msg::ParamValue &data) {
    const msg::DeviceIds ids = getDeviceIds();
    // RCLCPP_INFO(node->get_logger(), "[param/value] [%u/%u] %s = %g (type %u, tu %u/%u)", data.param_index, data.param_count, data.param_id.c_str(), data.param_value,
    //             data.param_type, data.sysid, data.compid);

    if(data.compid == ids.payload_component_id){
        // params value from the payload
        if(__notifyPayloadStatusChanged != NULL){
            double params[2] = {data.param_index, data.param_value};
            __notifyPayloadStatusChanged(PAYLOAD_PARAMS, params);
        }
    }
    else if(data.compid == ids.gimbal_component_id){
        // params value from the gimbal
        if(__notifyPayloadParamChanged != NULL){
            double params[2] = {data.param_index, data.param_value};
            char param_id[17] = {};                           
            std::strncpy(param_id, data.param_id.c_str(), sizeof(param_id) - 1);

            __notifyPayloadParamChanged(PAYLOAD_GB_PARAMS, param_id, params);
        }
    }
}

void PayloadRosInterface::onParamExtValue(const msg::ParamExtValue &data) {
    uint32_t value_uint32;
    std::memcpy(&value_uint32, data.param_value.data(), sizeof(value_uint32)); 
    // RCLCPP_INFO(node->get_logger(), "[param/ext_value] [%u/%u] %s = %u (type %u, tu %u/%u)", data.param_index, data.param_count, data.param_id.c_str(), value_uint32,
    //             data.param_type, data.sysid, data.compid);

    uint32_t param_uint32;
    std::memcpy(&param_uint32, data.param_value.data(), sizeof(param_uint32)); 

    if (__notifyPayloadParamChanged) {
        char param_id[17] = {};                                          
        std::strncpy(param_id, data.param_id.c_str(), sizeof(param_id) - 1);

        double params[2] = {static_cast<double>(data.param_index), static_cast<double>(param_uint32)};
        __notifyPayloadParamChanged(PAYLOAD_CAM_PARAMS, param_id, params);
    }
}

void PayloadRosInterface::onParamExtAck(const msg::ParamExtAck &data) {
    // RCLCPP_INFO(node->get_logger(), "[param/ext_ack] %s result=%u (tu %u/%u)", data.param_id.c_str(), data.param_result, data.sysid, data.compid);

    if(__notifyPayloadStatusChanged != NULL){
        double params[1] = {data.param_result};
        __notifyPayloadStatusChanged(PAYLOAD_PARAM_EXT_ACK, params);
    }
}

void PayloadRosInterface::onStatustext(const msg::Statustext &data) {
    // RCLCPP_INFO(node->get_logger(), "[status/statustext] severity=%u: %s", data.severity, data.text.c_str());

    char chunk[51] = {0};
    memcpy(chunk, data.text.c_str(), 50);

    size_t chunk_len = strnlen(chunk, 50);

    // Case 1: short text
    if (data.id == 0) {
        if(__notifyPayloadRecordChanged){
            double params[1] = {0.0};
            __notifyPayloadRecordChanged(PAYLOAD_RECORD_STATUS, chunk, params);
        }
        return;
    }

    // Case 2: long text
    auto& buf = statustext_buffers[data.id];

    buf.chunks[data.chunk_seq] = std::string(chunk, chunk_len);

    if (chunk_len == 50) {
        return;
    }

    std::string full_text;
    for (uint16_t i = 0; i <= data.chunk_seq; ++i) {
        auto it = buf.chunks.find(static_cast<uint8_t>(i));

        if (it == buf.chunks.end()) {
            return;
        }

        full_text += it->second;
    }

    statustext_buffers.erase(data.id);

    if(__notifyPayloadRecordChanged){
        double params[1] = {0.0};
        __notifyPayloadRecordChanged(PAYLOAD_RECORD_STATUS, const_cast<char*>(full_text.c_str()), params);
    }

}

void PayloadRosInterface::onDebug(const msg::Debug &data) {
    const msg::DeviceIds ids = getDeviceIds();
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[status/debug] ind=%u value=%g", data.ind, data.value);

    if(data.compid == ids.payload_component_id){
        // params value from the payload
        if(__notifyPayloadStatusChanged != NULL){
            double params[2] = {data.ind, data.value};
            __notifyPayloadStatusChanged(PAYLOAD_PARAMS, params);
        }
    }
    else if(data.compid == ids.gimbal_component_id){
        // params value from the gimbal
        if(__notifyPayloadParamChanged != NULL){
            double params[2] = {data.ind, data.value};
            __notifyPayloadParamChanged(PAYLOAD_GB_PARAMS, "", params);
        }
    }
}

void PayloadRosInterface::onComponentInformationBasic(const msg::ComponentInformationBasic &data) {
    // RCLCPP_INFO(node->get_logger(), "[status/component_information_basic] tu %u/%u: %s %s, software=%s, hardware=%s, serial=%s", data.sysid, data.compid, data.vendor_name.c_str(),
    //             data.model_name.c_str(), data.software_version.c_str(), data.hardware_version.c_str(), data.serial_number.c_str());

    if(__notifyPayloadInfoChanged != NULL){
        std::vector<std::string> info;
        info.push_back(data.model_name);
        info.push_back(data.software_version);
        info.push_back(data.serial_number);

        __notifyPayloadInfoChanged(PAYLOAD_COMP_INFO, info);
    }
}

void PayloadRosInterface::onDistanceSensor(const msg::DistanceSensor &data) {
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[status/distance_sensor] current=%u cm (min=%u max=%u)", data.current_distance,
    //                      data.min_distance, data.max_distance);

    if(__notifyPayloadStatusChanged != NULL){
        double params[3] = {data.horizontal_fov, data.vertical_fov, data.current_distance};
        __notifyPayloadStatusChanged(PAYLOAD_PARAM_DISTANCE_SENSOR, params);
    }
}

void PayloadRosInterface::onV2Extension(const msg::V2Extension &data) {
    // RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), PRINT_PERIOD_MS, "[status/v2_extension] message_type=%u -> %u/%u", data.message_type, data.target_system,
    //                      data.target_component);
    
    if (data.message_type != DET_MSG_TYPE) return;

    det_packet_t pkt;
    std::memcpy(&pkt, data.payload.data(), sizeof(det_packet_t));

    if (pkt.magic != DET_PACKET_MAGIC) {
        RCLCPP_WARN(node->get_logger(), "Detection packet: bad magic 0x%04x", pkt.magic);
        return;
    }
    if (pkt.version != DET_PACKET_VERSION) {
        RCLCPP_WARN(node->get_logger(), "Detection packet: version mismatch %d != %d", pkt.version, DET_PACKET_VERSION);
        return;
    }
    if (pkt.num_boxes > DET_MAX_BOXES) {
        pkt.num_boxes = DET_MAX_BOXES;
    }

    if (__notifyPayloadDetectionChanged) {
        __notifyPayloadDetectionChanged(pkt);
    }

}
 