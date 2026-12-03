# MAVLink PARAM_VALUE (22)
uint8 sysid          # system id of the sender device
uint8 compid         # component id of the sender device
string param_id      # char[16] Onboard parameter id, terminated by NULL if the length is less than 16 human-readable c...
float32 param_value  # Onboard parameter value
uint8 param_type     # MAV_PARAM_TYPE Onboard parameter type.
uint16 param_count   # Total number of onboard parameters
uint16 param_index   # Index of this onboard parameter
