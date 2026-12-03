# MAVLink PARAM_EXT_VALUE (322)
uint8 sysid             # system id of the sender device
uint8 compid            # component id of the sender device
string param_id         # char[16] Parameter id, terminated by NULL if the length is less than 16 human-readable chars and...
uint8[128] param_value  # Parameter value. Raw bytes, interpreted according to param_type; not a text string.
uint8 param_type        # MAV_PARAM_EXT_TYPE Parameter type.
uint16 param_count      # Total number of parameters
uint16 param_index      # Index of this parameter
