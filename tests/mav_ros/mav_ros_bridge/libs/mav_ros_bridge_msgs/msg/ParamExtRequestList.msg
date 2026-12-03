# MAVLink PARAM_EXT_REQUEST_LIST (321)
# The device sends each param in turn on topic param/ext_value (PARAM_EXT_VALUE 322)
# target_system / target_component: receiver IDs (from topic device_ids). 0 = broadcast
uint8 target_system     # System ID
uint8 target_component  # Component ID
