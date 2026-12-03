# MAVLink PARAM_REQUEST_READ (20)
# The device replies on topic param/value (PARAM_VALUE 22)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
string param_id         # char[16] Onboard parameter id, terminated by NULL if the length is less than 16 human-readable c...
int16 param_index       # Parameter index. Send -1 to use the param ID field as identifier (else the param id wil...
