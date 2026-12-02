# MAVLink PARAM_EXT_REQUEST_READ (320)
# The device replies on topic param/ext_value (PARAM_EXT_VALUE 322)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
string param_id         # char[16] Parameter id, terminated by NULL if the length is less than 16 human-readable chars and...
int16 param_index       # Parameter index. Set to -1 to use the Parameter ID field as identifier (else param_id w...
