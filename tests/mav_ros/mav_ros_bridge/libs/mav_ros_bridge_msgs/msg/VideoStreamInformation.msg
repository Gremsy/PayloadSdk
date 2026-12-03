# MAVLink VIDEO_STREAM_INFORMATION (269)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
uint8 stream_id         # Video Stream ID (1 for first, 2 for second, etc.)
uint8 count             # Number of streams available.
uint8 type              # VIDEO_STREAM_TYPE Type of stream.
uint16 flags            # VIDEO_STREAM_STATUS_FLAGS Bitmap of stream status flags.
float32 framerate       # [Hz] Frame rate.
uint16 resolution_h     # [pix] Horizontal resolution.
uint16 resolution_v     # [pix] Vertical resolution.
uint32 bitrate          # [bits/s] Bit rate.
uint16 rotation         # [deg] Video image rotation clockwise.
uint16 hfov             # [deg] Horizontal Field of view.
string name             # char[32] Stream name.
string uri              # char[160] Video stream URI (TCP, RTSP or SRT URI ground station should connect to) or port number...
uint8 encoding          # VIDEO_STREAM_ENCODING Encoding of stream.
uint8 camera_device_id  # Camera id of a non-MAVLink camera attached to an autopilot (1-6). 0 if the component is...
