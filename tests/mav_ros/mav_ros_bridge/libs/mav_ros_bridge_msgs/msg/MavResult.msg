# MAVLink enum MAV_RESULT: constants only (no data fields)
# Example: if (data.result == MavResult::MAV_RESULT_ACCEPTED)
uint8 MAV_RESULT_ACCEPTED = 0                       # Command is valid (is supported and has valid parameters), and was executed.
uint8 MAV_RESULT_TEMPORARILY_REJECTED = 1           # Command is valid, but cannot be executed at this time
uint8 MAV_RESULT_DENIED = 2                         # Command is invalid; it is supported but one or more parameter values are invalid (i.e
uint8 MAV_RESULT_UNSUPPORTED = 3                    # Command is not supported (unknown).
uint8 MAV_RESULT_FAILED = 4                         # Command is valid, but execution has failed
uint8 MAV_RESULT_IN_PROGRESS = 5                    # Command is valid and is being executed
uint8 MAV_RESULT_CANCELLED = 6                      # Command has been cancelled (as a result of receiving a COMMAND_CANCEL message).
uint8 MAV_RESULT_COMMAND_LONG_ONLY = 7              # Command is only accepted when sent as a COMMAND_LONG.
uint8 MAV_RESULT_COMMAND_INT_ONLY = 8               # Command is only accepted when sent as a COMMAND_INT.
uint8 MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME = 9  # Command is invalid because a frame is required and the specified frame is not supported.
uint8 MAV_RESULT_NOT_IN_CONTROL = 10                # Command has been rejected because source system is not in control of the target system/...
