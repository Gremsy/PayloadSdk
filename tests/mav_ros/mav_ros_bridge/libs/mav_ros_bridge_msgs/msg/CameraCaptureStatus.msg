# MAVLink CAMERA_CAPTURE_STATUS (262)
uint8 sysid                 # system id of the sender device
uint8 compid                # component id of the sender device
uint32 time_boot_ms         # [ms] Timestamp (time since system boot).
uint8 image_status          # Current status of image capturing (0: idle, 1: capture in progress, 2: interval set but...
uint8 video_status          # Current status of video capturing (0: idle, 1: capture in progress)
float32 image_interval      # [s] Image capture interval
uint32 recording_time_ms    # [ms] Elapsed time since recording started (0: Not supported/available). A GCS should compute...
float32 available_capacity  # [MiB] Available storage capacity.
int32 image_count           # Total number of images captured ('forever', or until reset using MAV_CMD_STORAGE_FORMAT).
uint8 camera_device_id      # Camera id of a non-MAVLink camera attached to an autopilot (1-6). 0 if the component is...
