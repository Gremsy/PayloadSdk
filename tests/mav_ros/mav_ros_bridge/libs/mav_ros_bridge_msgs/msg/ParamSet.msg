# MAVLink PARAM_SET (23)
# The device replies on topic param/value (PARAM_VALUE 22)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
string param_id         # char[16] Onboard parameter id, terminated by NULL if the length is less than 16 human-readable c...
float32 param_value     # Onboard parameter value
uint8 param_type        # MAV_PARAM_TYPE Onboard parameter type.
