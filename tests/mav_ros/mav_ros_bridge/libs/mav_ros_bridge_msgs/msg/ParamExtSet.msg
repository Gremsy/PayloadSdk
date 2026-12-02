# MAVLink PARAM_EXT_SET (323)
# The device replies on topic param/ext_ack (PARAM_EXT_ACK 324)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
string param_id         # char[16] Parameter id, terminated by NULL if the length is less than 16 human-readable chars and...
uint8[128] param_value  # Parameter value. Raw bytes, interpreted according to param_type; not a text string.
uint8 param_type        # MAV_PARAM_EXT_TYPE Parameter type.
