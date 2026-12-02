# MAVLink DEBUG (254)
uint8 sysid          # system id of the sender device
uint8 compid         # component id of the sender device
uint32 time_boot_ms  # [ms] Timestamp (time since system boot).
uint8 ind            # index of debug variable
float32 value        # DEBUG value
