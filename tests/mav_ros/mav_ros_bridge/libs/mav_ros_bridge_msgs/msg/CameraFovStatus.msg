# MAVLink CAMERA_FOV_STATUS (271)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
uint32 time_boot_ms     # [ms] Timestamp (time since system boot).
int32 lat_camera        # [degE7] Latitude of camera (INT32_MAX if unknown).
int32 lon_camera        # [degE7] Longitude of camera (INT32_MAX if unknown).
int32 alt_camera        # [mm] Altitude (MSL) of camera (INT32_MAX if unknown).
int32 lat_image         # [degE7] Latitude of center of image (INT32_MAX if unknown, INT32_MIN if at infinity, not inters...
int32 lon_image         # [degE7] Longitude of center of image (INT32_MAX if unknown, INT32_MIN if at infinity, not inter...
int32 alt_image         # [mm] Altitude (MSL) of center of image (INT32_MAX if unknown, INT32_MIN if at infinity, not ...
float32[4] q            # Quaternion of camera orientation (w, x, y, z order, zero-rotation is 1, 0, 0, 0)
float32 hfov            # [deg] Horizontal field of view (NaN if unknown).
float32 vfov            # [deg] Vertical field of view (NaN if unknown).
uint8 camera_device_id  # Camera id of a non-MAVLink camera attached to an autopilot (1-6). 0 if the component is...
