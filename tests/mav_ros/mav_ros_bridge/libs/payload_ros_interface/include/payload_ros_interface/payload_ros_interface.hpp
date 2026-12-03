#ifndef PAYLOAD_ROS_INTERFACE_H_
#define PAYLOAD_ROS_INTERFACE_H_

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "payload_ros_common.hpp"
#include "detection_packet.h"

#include <mav_ros_bridge_msgs/msg/command_long.hpp>
#include <mav_ros_bridge_msgs/msg/gimbal_device_set_attitude.hpp>
#include <mav_ros_bridge_msgs/msg/global_position_int.hpp>
#include <mav_ros_bridge_msgs/msg/gps_raw_int.hpp>
#include <mav_ros_bridge_msgs/msg/system_time.hpp>
#include <mav_ros_bridge_msgs/msg/param_request_read.hpp>
#include <mav_ros_bridge_msgs/msg/param_request_list.hpp>
#include <mav_ros_bridge_msgs/msg/param_set.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_request_read.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_request_list.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_set.hpp>

#include <mav_ros_bridge_msgs/msg/device_ids.hpp>
#include <mav_ros_bridge_msgs/msg/command_ack.hpp>
#include <mav_ros_bridge_msgs/msg/gimbal_device_attitude_status.hpp>
#include <mav_ros_bridge_msgs/msg/mount_orientation.hpp>
#include <mav_ros_bridge_msgs/msg/camera_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_settings.hpp>
#include <mav_ros_bridge_msgs/msg/storage_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_capture_status.hpp>
#include <mav_ros_bridge_msgs/msg/video_stream_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_fov_status.hpp>
#include <mav_ros_bridge_msgs/msg/param_value.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_value.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_ack.hpp>
#include <mav_ros_bridge_msgs/msg/statustext.hpp>
#include <mav_ros_bridge_msgs/msg/debug.hpp>
#include <mav_ros_bridge_msgs/msg/component_information_basic.hpp>
#include <mav_ros_bridge_msgs/msg/distance_sensor.hpp>
#include <mav_ros_bridge_msgs/msg/v2_extension.hpp>


namespace msg = mav_ros_bridge_msgs::msg;

class PayloadRosInterface 
{
public:
    typedef std::function<void(int event, std::vector<std::string> info)> payload_info_callback_t;
    typedef std::function<void(int event, double* param)> payload_status_callback_t;
    typedef std::function<void(int event, char* param_char, double* param_double)> payload_param_callback_t;
    typedef std::function<void(int event, char* param_char, double* param_double)> payload_streamInfo_callback_t;
    typedef std::function<void(int event, char* param_char, double* param_double)> payload_recordInfo_callback_t;
    typedef std::function<void(const det_packet_t& pkt)> payload_detection_callback_t;

    explicit PayloadRosInterface(const std::string &ns = "payload");
    ~PayloadRosInterface();


    void regPayloadInfoChanged(payload_info_callback_t func);
    payload_info_callback_t __notifyPayloadInfoChanged = NULL;

    void regPayloadStatusChanged(payload_status_callback_t func);
    payload_status_callback_t __notifyPayloadStatusChanged = NULL;

    void regPayloadParamChanged(payload_param_callback_t func);
    payload_param_callback_t __notifyPayloadParamChanged = NULL;

    void regPayloadStreamChanged(payload_streamInfo_callback_t func);
    payload_streamInfo_callback_t __notifyPayloadStreamChanged = NULL;

    void regPayloadRecordInfoChanged(payload_recordInfo_callback_t func);
    payload_recordInfo_callback_t __notifyPayloadRecordChanged = NULL;

    void regPayloadDetectionChanged(payload_detection_callback_t func);
    payload_detection_callback_t __notifyPayloadDetectionChanged = NULL;

    bool connect();
    void disconnect();
    msg::DeviceIds getDeviceIds();

    // ---------------- Camera ----------------
    void setPayloadCameraParam(char param_id[], uint32_t param_value, uint8_t param_type);
    void getPayloadCameraSettingList();
    void getPayloadCameraSettingByID(char *ID);
    void getPayloadCameraSettingByIndex(uint8_t idx);
    void getPayloadStorage();
    void getPayloadCaptureStatus();
    void getPayloadCameraMode();
    void getPayloadCameraInformation();
    void getPayloadCameraStreamingInformation(uint32_t stream_id = 0);
    void getPayloadComponentBasicInformation();
    void setPayloadCameraMode(CAMERA_MODE mode);
    void setPayloadCameraCaptureImage(float = 0);
    void setPayloadCameraStopImage();
    void setPayloadCameraRecordVideoStart();
    void setPayloadCameraRecordVideoStop();
    void setPayloadCameraFFCMode(uint8_t mode);
    void getPayloadCameraFFCMode(uint8_t &mode);
    void setPayloadCameraFFCTrigg();
    void setPayloadCameraWBOnePushTrigg();
    void setPayloadStreamBitrate(uint32_t cam_id, uint32_t bitrate);
    void setPayloadStreamResolution(uint32_t cam_id, uint32_t resolution_lv);
    void setPayloadStreamProfile(uint32_t cam_id, uint32_t enc_profile);
    uint32_t getPayloadStreamBitrate();
    void setCameraExtSettings_SpotAE_Display(uint8_t mode);
    void setCameraExtSettings_SpotAE_Mode(uint8_t mode);
    void setCameraExtSettings_SpotAE_Position(uint8_t x, uint8_t y, uint8_t w, uint8_t h);
    void getPayloadCameraFOVStatus(camera_type_t cam_type);
    void setCameraZoom(float zoomType, float zoomValue);
    void setCameraZoomTarget(float target_level);
    void setCameraFocus(float focusType, float focusValue = 0);

    // ---------------- Gimbal ----------------
    void setPayloadGimbalParamByID(char *param_id, float param_value);
    void sendPayloadGimbalCalibGyro();
    void sendPayloadGimbalCalibAccel();
    void sendPayloadGimbalCalibMotor();
    void sendPayloadGimbalSearchHome();
    void sendPayloadGimbalAutoTune(bool status);
    void getPayloadGimbalSettingList();
    void getPayloadGimbalSettingByID(char *ID);
    void getPayloadGimbalSettingByIndex(uint8_t idx);
    void setGimbalSpeed(float spd_pitch, float spd_roll, float spd_yaw, input_mode_t mode);
    uint16_t getGimbalDeviceStatusFlags();
    void setGimbalMode(uint16_t mode);
    void setGimbalMove_MAVLinkV1(float pitch, float roll, float yaw, input_mode_t mode);

    // ---------------- App payload ----------------
    void setPayloadStandbyMode(bool mode);
    void setPayloadRestartApps(uint8_t app_id);
    void setPayloadTriggerAdvanceFeatures(uint8_t feat_id, bool opt);
    void setPayloadObjectTrackingMode(float mode);
    void setPayloadObjectTrackingPosition(float pos_x = 960, float pos_y = 540, float width = 128, float height = 128);

    // ---------------- Param / stream ----------------
    void requestParamValue(uint8_t pIndex);
    void setParamRate(int pIndex, uint16_t time_ms);
    void requestMessageStreamInterval();                            
    void sendPayloadRequestStreamRate(int index, uint16_t time_ms); // MAV_CMD_SET_MESSAGE_INTERVAL 

    // ---------------- GPS / system time ----------------
    void sendPayloadGPSPosition(const msg::GlobalPositionInt &data); // position/global_position_int -> GLOBAL_POSITION_INT (33)
    void sendPayloadGPSRawInt(const msg::GpsRawInt &data);           // position/gps_raw_int -> GPS_RAW_INT (24)
    void sendPayloadSystemTime(const msg::SystemTime &data);         // system_time -> SYSTEM_TIME (2)

    // ================= Publishers =================
    void sendCommand(const msg::CommandLong &data);                             // command/long -> COMMAND_LONG (76). 
    void sendGimbalDeviceSetAttitude(const msg::GimbalDeviceSetAttitude &data); // gimbal/device_set_attitude -> GIMBAL_DEVICE_SET_ATTITUDE (284)
    void sendParamRequestRead(const msg::ParamRequestRead &data);               // param/request_read -> PARAM_REQUEST_READ (20)
    void sendParamRequestList(const msg::ParamRequestList &data);               // param/request_list -> PARAM_REQUEST_LIST (21)
    void sendParamSet(const msg::ParamSet &data);                               // param/set -> PARAM_SET (23)
    void sendParamExtRequestRead(const msg::ParamExtRequestRead &data);         // param/ext_request_read -> PARAM_EXT_REQUEST_READ (320)
    void sendParamExtRequestList(const msg::ParamExtRequestList &data);         // param/ext_request_list -> PARAM_EXT_REQUEST_LIST (321)
    void sendParamExtSet(const msg::ParamExtSet &data);                         // param/ext_set -> PARAM_EXT_SET (323)

private:
    static rclcpp::QoS latched(size_t depth = 1);

    // ---------------- callback ----------------
    void onDeviceIds(const msg::DeviceIds &data);
    void onCommandAck(const msg::CommandAck &data);
    void onGimbalAttitude(const msg::GimbalDeviceAttitudeStatus &data);
    void onMountOrientation(const msg::MountOrientation &data);
    void onCameraInformation(const msg::CameraInformation &data);
    void onCameraSettings(const msg::CameraSettings &data);
    void onStorageInformation(const msg::StorageInformation &data);
    void onCameraCaptureStatus(const msg::CameraCaptureStatus &data);
    void onVideoStreamInformation(const msg::VideoStreamInformation &data);
    void onCameraFovStatus(const msg::CameraFovStatus &data);
    void onParamValue(const msg::ParamValue &data);
    void onParamExtValue(const msg::ParamExtValue &data);
    void onParamExtAck(const msg::ParamExtAck &data);
    void onStatustext(const msg::Statustext &data);
    void onDebug(const msg::Debug &data);
    void onComponentInformationBasic(const msg::ComponentInformationBasic &data);
    void onDistanceSensor(const msg::DistanceSensor &data);
    void onV2Extension(const msg::V2Extension &data);

    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::thread spin_thread;

    // Publishers
    rclcpp::Publisher<msg::CommandLong>::SharedPtr command_pub;
    rclcpp::Publisher<msg::GimbalDeviceSetAttitude>::SharedPtr gimbal_set_attitude_pub;
    rclcpp::Publisher<msg::GlobalPositionInt>::SharedPtr global_position_pub;
    rclcpp::Publisher<msg::GpsRawInt>::SharedPtr gps_raw_pub;
    rclcpp::Publisher<msg::SystemTime>::SharedPtr system_time_pub;
    rclcpp::Publisher<msg::ParamRequestRead>::SharedPtr param_read_pub;
    rclcpp::Publisher<msg::ParamRequestList>::SharedPtr param_list_pub;
    rclcpp::Publisher<msg::ParamSet>::SharedPtr param_set_pub;
    rclcpp::Publisher<msg::ParamExtRequestRead>::SharedPtr param_ext_read_pub;
    rclcpp::Publisher<msg::ParamExtRequestList>::SharedPtr param_ext_list_pub;
    rclcpp::Publisher<msg::ParamExtSet>::SharedPtr param_ext_set_pub;

    // Subscribers
    rclcpp::Subscription<msg::DeviceIds>::SharedPtr device_ids_sub;
    rclcpp::Subscription<msg::CommandAck>::SharedPtr command_ack_sub;
    rclcpp::Subscription<msg::GimbalDeviceAttitudeStatus>::SharedPtr attitude_sub;
    rclcpp::Subscription<msg::MountOrientation>::SharedPtr mount_sub;
    rclcpp::Subscription<msg::CameraInformation>::SharedPtr information_sub;
    rclcpp::Subscription<msg::CameraSettings>::SharedPtr settings_sub;
    rclcpp::Subscription<msg::StorageInformation>::SharedPtr storage_sub;
    rclcpp::Subscription<msg::CameraCaptureStatus>::SharedPtr capture_sub;
    rclcpp::Subscription<msg::VideoStreamInformation>::SharedPtr video_stream_sub;
    rclcpp::Subscription<msg::CameraFovStatus>::SharedPtr fov_sub;
    rclcpp::Subscription<msg::ParamValue>::SharedPtr param_value_sub;
    rclcpp::Subscription<msg::ParamExtValue>::SharedPtr param_ext_value_sub;
    rclcpp::Subscription<msg::ParamExtAck>::SharedPtr param_ext_ack_sub;
    rclcpp::Subscription<msg::Statustext>::SharedPtr statustext_sub;
    rclcpp::Subscription<msg::Debug>::SharedPtr debug_sub;
    rclcpp::Subscription<msg::ComponentInformationBasic>::SharedPtr component_sub;
    rclcpp::Subscription<msg::DistanceSensor>::SharedPtr distance_sub;
    rclcpp::Subscription<msg::V2Extension>::SharedPtr v2_extension_sub;

    std::mutex ids_mutex;
    std::condition_variable ids_cv;
    msg::DeviceIds device_ids;
    bool device_ids_received = false;

    std::atomic<uint16_t> current_gb_device_flags{0};
    std::map<uint16_t, StatusTextBuffer> statustext_buffers;
};

#endif
