# MAVLink MOUNT_ORIENTATION (265)
uint8 sysid           # system id of the sender device
uint8 compid          # component id of the sender device
uint32 time_boot_ms   # [ms] Timestamp (time since system boot).
float32 roll          # [deg] Roll in global frame (set to NaN for invalid).
float32 pitch         # [deg] Pitch in global frame (set to NaN for invalid).
float32 yaw           # [deg] Yaw relative to vehicle (set to NaN for invalid).
float32 yaw_absolute  # [deg] Yaw in absolute frame relative to Earth's North, north is 0 (set to NaN for invalid).
