# MAVLink CAMERA_SETTINGS (260)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
uint32 time_boot_ms     # [ms] Timestamp (time since system boot).
uint8 mode_id           # CAMERA_MODE Camera mode
float32 zoom_level      # Current zoom level as a percentage of the full range (0.0 to 100.0, NaN if not known)
float32 focus_level     # Current focus level as a percentage of the full range (0.0 to 100.0, NaN if not known)
uint8 camera_device_id  # Camera id of a non-MAVLink camera attached to an autopilot (1-6). 0 if the component is...
