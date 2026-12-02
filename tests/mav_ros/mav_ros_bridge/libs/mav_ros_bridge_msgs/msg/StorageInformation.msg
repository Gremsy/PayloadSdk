# MAVLink STORAGE_INFORMATION (261)
uint8 sysid                 # system id of the sender device
uint8 compid                # component id of the sender device
uint32 time_boot_ms         # [ms] Timestamp (time since system boot).
uint8 storage_id            # Storage ID (1 for first, 2 for second, etc.)
uint8 storage_count         # Number of storage devices
uint8 status                # STORAGE_STATUS Status of storage
float32 total_capacity      # [MiB] Total capacity. If storage is not ready (STORAGE_STATUS_READY) value will be ignored.
float32 used_capacity       # [MiB] Used capacity. If storage is not ready (STORAGE_STATUS_READY) value will be ignored.
float32 available_capacity  # [MiB] Available storage capacity. If storage is not ready (STORAGE_STATUS_READY) value will b...
float32 read_speed          # [MiB/s] Read speed.
float32 write_speed         # [MiB/s] Write speed.
uint8 type                  # STORAGE_TYPE Type of storage
string name                 # char[32] Textual storage name to be used in UI (microSD 1, Internal Memory, etc.) This is a NULL...
uint8 storage_usage         # STORAGE_USAGE_FLAG Flags indicating whether this instance is preferred storage for photos, videos, etc. No...
