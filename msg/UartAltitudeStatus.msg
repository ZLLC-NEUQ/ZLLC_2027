# Response from the Altitude Cruise flight task to uart_takeoff.

uint64 timestamp
uint32 request_id
uint8 state
uint8 STATE_PREPARED = 1
uint8 STATE_ACTIVE = 2
uint8 STATE_REACHED = 3
uint8 STATE_REJECTED = 4
uint8 STATE_CANCELLED = 5
float32 target_z
