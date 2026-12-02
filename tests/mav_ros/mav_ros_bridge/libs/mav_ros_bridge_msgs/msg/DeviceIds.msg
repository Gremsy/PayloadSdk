# (gimbal / camera / payload IDs are updated from received messages).
uint8 bridge_system_id
uint8 bridge_component_id
uint8 payload_system_id
uint8 payload_component_id
uint8 gimbal_system_id
uint8 gimbal_component_id
uint8 camera_system_id
uint8 camera_component_id
bool payload_found  # true = the bridge received a message from the payload app (payload_system_id is valid)
