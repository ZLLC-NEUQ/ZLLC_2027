# Private request from the uart_takeoff module to the Altitude Cruise flight task.
# This is an experimental, on-board-only interface; it is not a radio protocol.

uint64 timestamp
uint32 request_id
uint8 action
uint8 ACTION_PREPARE = 1
uint8 ACTION_CANCEL = 3
float32 height_m
