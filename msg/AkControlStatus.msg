# Local AK authority and interlocks. Never sent in the 29-byte packet.
uint64 timestamp
uint64 timestamp_sample  # [us] last command reception
uint8 channel            # [@range 0,18] 0 disables AK control
uint8 state
uint8 DISABLED = 0
uint8 NOT_IN_FLIGHT = 1
uint8 RC_UNAVAILABLE = 2
uint8 STICK_OVERRIDE = 3
uint8 POSITION_UNAVAILABLE = 4
uint8 STREAM_UNAVAILABLE = 5
uint8 SWITCH_LOW = 6
uint8 CYCLE_SWITCH = 7
uint8 ACTIVE = 8
uint8 ESTIMATOR_RESET = 9
uint8 CHANNEL_CONFLICT = 10
uint8 ORB_QUEUE_LENGTH = 4 # Preserve exit notification when the Position task is destroyed

uint8 AID_PAUSED = 11    # No authority, briefly waiting for fusion
uint8 RECOVERING = 12    # No authority, waiting for stable aiding and fresh targets
uint64 target_valid_since # [us] Driver clock, zero if invalid
uint64 aid_loss_since     # [us] First failed check during current interruption
uint64 recovery_since     # [us] First good check after a brief interruption
uint8 aid_reason          # Current failed check, zero if none or not evaluated
uint8 lock_state          # State that cancelled permission, cleared on release
uint8 lock_reason         # Aiding detail captured on lock
uint8 target_flags        # Most recent received flags
bool target_fresh         # Latest received frame is younger than the timeout
bool target_valid         # Fresh and valid per driver, independent of authority
uint8 AID_OK = 0
uint8 LOCAL_STALE = 1
uint8 LOCAL_INVALID = 2
uint8 HEIGHT_INVALID = 3
uint8 EKF_UNHEALTHY = 4
uint8 EKF_CHANGED = 5
uint8 FLOW_STALE = 6
uint8 FLOW_REJECTED = 7
uint8 FLOW_NOT_FUSED = 8
uint8 RANGE_STALE = 9
uint8 RANGE_REJECTED = 10
uint8 RANGE_NOT_FUSED = 11
uint8 RANGE_INVALID = 12
