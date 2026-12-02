# MAVLink PARAM_EXT_ACK (324)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
string param_id         # char[16] Parameter id, terminated by NULL if the length is less than 16 human-readable chars and...
uint8[128] param_value  # Parameter value (new value if PARAM_ACK_ACCEPTED, current value otherwise). Raw bytes, ...
uint8 param_type        # MAV_PARAM_EXT_TYPE Parameter type.
uint8 param_result      # PARAM_ACK Result code.
