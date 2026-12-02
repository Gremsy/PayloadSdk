# MAVLink CAMERA_INFORMATION (259)
uint8 sysid                    # system id of the sender device
uint8 compid                   # component id of the sender device
uint32 time_boot_ms            # [ms] Timestamp (time since system boot).
uint8[32] vendor_name          # Name of the camera vendor
uint8[32] model_name           # Name of the camera model
uint32 firmware_version        # Version of the camera firmware, encoded as: `(Dev & 0xff) << 24 + (Patch & 0xff) << 16 ...
float32 focal_length           # [mm] Focal length. Use NaN if not known.
float32 sensor_size_h          # [mm] Image sensor size horizontal. Use NaN if not known.
float32 sensor_size_v          # [mm] Image sensor size vertical. Use NaN if not known.
uint16 resolution_h            # [pix] Horizontal image resolution. Use 0 if not known.
uint16 resolution_v            # [pix] Vertical image resolution. Use 0 if not known.
uint8 lens_id                  # Reserved for a lens ID. Use 0 if not known.
uint32 flags                   # CAMERA_CAP_FLAGS Bitmap of camera capability flags.
uint16 cam_definition_version  # Camera definition version (iteration). Use 0 if not known.
string cam_definition_uri      # char[140] Camera definition URI (if any, otherwise only basic functions will be available). HTTP-...
uint8 gimbal_device_id         # Gimbal id of a gimbal associated with this camera. This is the component id of the gimb...
uint8 camera_device_id         # Camera id of a non-MAVLink camera attached to an autopilot (1-6). 0 if the component is...
