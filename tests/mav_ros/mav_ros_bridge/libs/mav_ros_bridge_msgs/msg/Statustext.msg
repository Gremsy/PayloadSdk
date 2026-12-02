# MAVLink STATUSTEXT (253)
uint8 sysid      # system id of the sender device
uint8 compid     # component id of the sender device
uint8 severity   # MAV_SEVERITY Severity of status. Relies on the definitions within RFC-5424.
string text      # char[50] Status text message, without null termination character. UTF-8 encoded.
uint16 id        # Unique (opaque) identifier for this statustext message. May be used to reassemble a log...
uint8 chunk_seq  # This chunk's sequence number; indexing is from zero. Any null character in the text fie...
