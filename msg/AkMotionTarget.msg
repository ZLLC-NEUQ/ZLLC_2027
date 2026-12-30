# UART AK companion intent only. This topic never grants control authority.
# A consumer must check target_valid, age, mode and independent flight permissions.

uint64 timestamp                 # [us] Publication time
uint64 timestamp_sample          # [us] Local reception time of last CRC-valid frame
uint64 valid_since               # [us] Start of continuous valid commands, cleared on withdrawal or timeout
uint32 TIMEOUT_US = 200000        # Targets expire at this age even if the publisher stops
uint8 FLAG_ALIVE = 1
uint8 FLAG_CONTROL = 2

float32 vx                       # [m/s] [@frame NED] North velocity, NaN when invalid
float32 vy                       # [m/s] [@frame NED] East velocity, NaN when invalid
float32 z                        # [m] [@frame NED] Absolute down position, NaN when invalid
float32 yaw                      # [rad] [@frame NED] Absolute heading, NaN when invalid
float32 omega                    # [rad/s] Companion angular rate, NaN when invalid
uint8 orgpi_flags                # Raw wire flags of last CRC-valid frame
bool alive                       # Alive declared, no reserved bits, fresh frame
bool target_valid                # Fresh, Alive and Control set, legal flags and yaw
bool timed_out                   # No CRC-valid frame within TIMEOUT_US
