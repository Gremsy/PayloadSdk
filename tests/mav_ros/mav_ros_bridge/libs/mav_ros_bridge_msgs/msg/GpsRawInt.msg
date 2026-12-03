# MAVLink GPS_RAW_INT (24)
uint64 time_usec          # [us] Timestamp (UNIX Epoch time or time since system boot). The receiving end can infer time...
uint8 fix_type            # GPS_FIX_TYPE GPS fix type.
int32 lat                 # [degE7] Latitude (WGS84, EGM96 ellipsoid)
int32 lon                 # [degE7] Longitude (WGS84, EGM96 ellipsoid)
int32 alt                 # [mm] Altitude (MSL). Positive for up. Note that virtually all GPS modules provide the MSL al...
uint16 eph                # GPS HDOP horizontal dilution of position (unitless * 100). If unknown, set to: UINT16_MAX
uint16 epv                # GPS VDOP vertical dilution of position (unitless * 100). If unknown, set to: UINT16_MAX
uint16 vel                # [cm/s] GPS ground speed. If unknown, set to: UINT16_MAX
uint16 cog                # [cdeg] Course over ground (NOT heading, but direction of movement) in degrees * 100, 0.0..359....
uint8 satellites_visible  # Number of satellites visible. If unknown, set to UINT8_MAX
int32 alt_ellipsoid       # [mm] Altitude (above WGS84, EGM96 ellipsoid). Positive for up.
uint32 h_acc              # [mm] Position uncertainty.
uint32 v_acc              # [mm] Altitude uncertainty.
uint32 vel_acc            # [mm/s] Speed uncertainty.
uint32 hdg_acc            # [degE5] Heading / track uncertainty
uint16 yaw                # [cdeg] Yaw in earth frame from north. Use 0 if this GPS does not provide yaw. Use UINT16_MAX i...
