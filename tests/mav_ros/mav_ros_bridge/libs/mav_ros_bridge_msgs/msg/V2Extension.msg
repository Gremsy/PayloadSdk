# MAVLink V2_EXTENSION (248)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
uint8 target_network    # Network ID (0 for broadcast)
uint8 target_system     # System ID (0 for broadcast)
uint8 target_component  # Component ID (0 for broadcast)
uint16 message_type     # A code that identifies the software component that understands this message (analogous ...
uint8[249] payload      # Variable length payload. The length must be encoded in the payload as part of the messa...
