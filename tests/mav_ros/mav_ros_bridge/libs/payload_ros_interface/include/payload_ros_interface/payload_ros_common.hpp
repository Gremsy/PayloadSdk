#ifndef PAYLOAD_ROS_COMMON_HPP
#define PAYLOAD_ROS_COMMON_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <string>

// ======================================================================
//  MAVLink enums
//  Copied from MAVLink C headers: mavlink/v2.0/common/common.h
//  HAVE_ENUM_* guards kept: safe if <common/mavlink.h> is included first.
// ======================================================================

// common.h: enum CAMERA_MODE
/** @brief Camera Modes. */
#ifndef HAVE_ENUM_CAMERA_MODE
#define HAVE_ENUM_CAMERA_MODE
typedef enum CAMERA_MODE
{
   CAMERA_MODE_IMAGE=0, /* Camera is in image/photo capture mode. | */
   CAMERA_MODE_VIDEO=1, /* Camera is in video capture mode. | */
   CAMERA_MODE_IMAGE_SURVEY=2, /* Camera is in image survey capture mode. It allows for camera controller to do specific settings for surveys. | */
   CAMERA_MODE_ENUM_END=3, /*  | */
} CAMERA_MODE;
#endif

// common.h: enum CAMERA_ZOOM_TYPE
/** @brief Zoom types for MAV_CMD_SET_CAMERA_ZOOM */
#ifndef HAVE_ENUM_CAMERA_ZOOM_TYPE
#define HAVE_ENUM_CAMERA_ZOOM_TYPE
typedef enum CAMERA_ZOOM_TYPE
{
   ZOOM_TYPE_STEP=0, /* Zoom one step increment (-1 for wide, 1 for tele) | */
   ZOOM_TYPE_CONTINUOUS=1, /* Continuous normalized zoom in/out rate until stopped. Range -1..1, negative: wide, positive: narrow/tele, 0 to stop zooming. Other values should be clipped to the range. | */
   ZOOM_TYPE_RANGE=2, /* Zoom value as proportion of full camera range (a percentage value between 0.0 and 100.0) | */
   ZOOM_TYPE_FOCAL_LENGTH=3, /* Zoom value/variable focal length in millimetres. Note that there is no message to get the valid zoom range of the camera, so this can type can only be used for cameras where the zoom range is known (implying that this cannot reliably be used in a GCS for an arbitrary camera) | */
   ZOOM_TYPE_HORIZONTAL_FOV=4, /* Zoom value as horizontal field of view in degrees. | */
   CAMERA_ZOOM_TYPE_ENUM_END=5, /*  | */
} CAMERA_ZOOM_TYPE;
#endif

// common.h: enum GIMBAL_DEVICE_FLAGS
/** @brief Flags for gimbal device (lower level) operation. */
#ifndef HAVE_ENUM_GIMBAL_DEVICE_FLAGS
#define HAVE_ENUM_GIMBAL_DEVICE_FLAGS
typedef enum GIMBAL_DEVICE_FLAGS
{
   GIMBAL_DEVICE_FLAGS_RETRACT=1, /* Set to retracted safe position (no stabilization), takes precedence over all other flags. | */
   GIMBAL_DEVICE_FLAGS_NEUTRAL=2, /* Set to neutral/default position, taking precedence over all other flags except RETRACT. Neutral is commonly forward-facing and horizontal (roll=pitch=yaw=0) but may be any orientation. | */
   GIMBAL_DEVICE_FLAGS_ROLL_LOCK=4, /* Lock roll angle to absolute angle relative to horizon (not relative to vehicle). This is generally the default with a stabilizing gimbal. | */
   GIMBAL_DEVICE_FLAGS_PITCH_LOCK=8, /* Lock pitch angle to absolute angle relative to horizon (not relative to vehicle). This is generally the default with a stabilizing gimbal. | */
   GIMBAL_DEVICE_FLAGS_YAW_LOCK=16, /* Lock yaw angle to absolute angle relative to North (not relative to vehicle). If this flag is set, the yaw angle and z component of angular velocity are relative to North (earth frame, x-axis pointing North), else they are relative to the vehicle heading (vehicle frame, earth frame rotated so that the x-axis is pointing forward). | */
   GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME=32, /* Yaw angle and z component of angular velocity are relative to the vehicle heading (vehicle frame, earth frame rotated such that the x-axis is pointing forward). | */
   GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME=64, /* Yaw angle and z component of angular velocity are relative to North (earth frame, x-axis is pointing North). | */
   GIMBAL_DEVICE_FLAGS_ACCEPTS_YAW_IN_EARTH_FRAME=128, /* Gimbal device can accept yaw angle inputs relative to North (earth frame). This flag is only for reporting (attempts to set this flag are ignored). | */
   GIMBAL_DEVICE_FLAGS_RC_EXCLUSIVE=256, /* The gimbal orientation is set exclusively by the RC signals feed to the gimbal's radio control inputs. MAVLink messages for setting the gimbal orientation (GIMBAL_DEVICE_SET_ATTITUDE) are ignored. | */
   GIMBAL_DEVICE_FLAGS_RC_MIXED=512, /* The gimbal orientation is determined by combining/mixing the RC signals feed to the gimbal's radio control inputs and the MAVLink messages for setting the gimbal orientation (GIMBAL_DEVICE_SET_ATTITUDE). How these two controls are combined or mixed is not defined by the protocol but is up to the implementation. | */
   GIMBAL_DEVICE_FLAGS_ENUM_END=513, /*  | */
} GIMBAL_DEVICE_FLAGS;
#endif

// ======================================================================
//  Payload SDK enums
// ======================================================================

// Event of status callbacks
enum payload_status_event_t {
    PAYLOAD_CAM_CAPTURE_STATUS = 0,
    PAYLOAD_CAM_STORAGE_INFO,
    PAYLOAD_COMP_INFO,
    PAYLOAD_CAM_SETTINGS,
    PAYLOAD_CAM_PARAMS,

    PAYLOAD_GB_ATTITUDE,
    PAYLOAD_GB_PARAMS,
    PAYLOAD_ACK,

    PAYLOAD_CAM_INFO,
    PAYLOAD_CAM_STREAMINFO,

    PAYLOAD_PARAMS,
    PAYLOAD_PARAM_EXT_ACK,

    PAYLOAD_PARAM_CAM_FOV_STATUS,
    PAYLOAD_PARAM_DISTANCE_SENSOR,

    PAYLOAD_RECORD_STATUS,
};

// Payload app param index (setParamRate, requestParamValue)
enum payload_param_index_t {
    PARAM_EO_ZOOM_LEVEL = 0,
    PARAM_IR_ZOOM_LEVEL,
    PARAM_LRF_RANGE,
    PARAM_TRACK_POS_X,
    PARAM_TRACK_POS_Y,
    PARAM_TRACK_POS_W,
    PARAM_TRACK_POS_H,
    PARAM_TRACK_STATUS,
    PARAM_LRF_OFSET_X,
    PARAM_LRF_OFSET_Y,
    PARAM_TARGET_COOR_LON,
    PARAM_TARGET_COOR_LAT,
    PARAM_TARGET_COOR_ALT,
    PARAM_PAYLOAD_GPS_LON,
    PARAM_PAYLOAD_GPS_LAT,
    PARAM_PAYLOAD_GPS_ALT,
    PARAM_PAYLOAD_APP_VER_X,
    PARAM_PAYLOAD_APP_VER_Y,
    PARAM_PAYLOAD_APP_VER_Z,
    PARAM_CAM_VIEW_MODE,
    PARAM_CAM_REC_SOURCE,
    PARAM_CAM_IR_TYPE,
    PARAM_CAM_IR_PALETTE_ID,
    PARAM_CAM_IR_FFC_MODE,
    PARAM_GIMBAL_MODE,

    PARAM_IR_TEMP_MAX,
    PARAM_IR_TEMP_MIN,
    PARAM_IR_TEMP_MEAN,

    PARAM_COUNT
};

enum param_type {
    PARAM_TYPE_UINT8 = 1,
    PARAM_TYPE_INT8,
    PARAM_TYPE_UINT16,
    PARAM_TYPE_INT16,
    PARAM_TYPE_UINT32,
    PARAM_TYPE_INT32,
    PARAM_TYPE_UINT64,
    PARAM_TYPE_INT64,
    PARAM_TYPE_REAL32,
    PARAM_TYPE_REAL64,
};

enum input_mode_t {
    INPUT_ANGLE = 1,
    INPUT_SPEED = 2,
};

enum camera_type_t {
    CAMERA_EO = 0,
    CAMERA_IR,
};

enum payloadsdk_zoom_mode_t {
    PAYLOADSDK_ZOOM_OUT  = -1,
    PAYLOADSDK_ZOOM_STOP = 0,
    PAYLOADSDK_ZOOM_IN   = 1,
    PAYLOADSDK_ZOOM_WIDE = 2,
    PAYLOADSDK_ZOOM_TELE = 3,
    PAYLOADSDK_ZOOM_POS  = 4,
};

enum Camera_Zoom_Value {
    ZOOM_OUT  = -1,
    ZOOM_STOP = 0,
    ZOOM_IN   = 1,
};

enum ffc_mode_t {
    FFC_MODE_MANUAL = 0,
    FFC_MODE_AUTO,
    FFC_MODE_END,
};

// ======================================================================
//  Internal types
// ======================================================================

// Long STATUSTEXT split into chunks: chunk_seq -> text
struct StatusTextBuffer {
    std::map<uint8_t, std::string> chunks;
};

// ======================================================================
//  Helpers
// ======================================================================

constexpr float NaN = std::numeric_limits<float>::quiet_NaN();

inline float to_deg(float rad) {
    return rad * static_cast<float>(180.0 / M_PI);
}

inline float to_rad(float deg) {
    return deg * static_cast<float>(M_PI / 180.0);
}

// Euler (rad) -> quaternion {w, x, y, z}. Same as mavlink_euler_to_quaternion()
inline std::array<float, 4> euler_to_quaternion(float roll, float pitch, float yaw) {
    const float cr = std::cos(roll / 2), sr = std::sin(roll / 2);
    const float cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    const float cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

// Quaternion {w, x, y, z} -> Euler (rad). Same as mavlink_quaternion_to_euler()
inline void quaternion_to_euler(const std::array<float, 4> &q, float &roll, float &pitch, float &yaw) {
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    roll  = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    pitch = std::asin(std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f)); // clamp: avoid NaN from rounding
    yaw   = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

// uint8[N] holding a string (e.g. CAMERA_INFORMATION.vendor_name) -> std::string
template <size_t N> std::string bytes_to_string(const std::array<uint8_t, N> &bytes) {
    const char *s = reinterpret_cast<const char *>(bytes.data());
    return std::string(s, strnlen(s, N));
}

#endif // PAYLOAD_ROS_COMMON_HPP