# MAVLink PARAM_REQUEST_LIST (21)
# The device sends each param in turn on topic param/value (PARAM_VALUE 22)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
