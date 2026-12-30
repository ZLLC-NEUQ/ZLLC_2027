# MTF-02P telemetry in native sensor axes. Fields for the other protocol are zero.
uint64 timestamp        # [us] Publication time
uint64 timestamp_sample # [us] Local UART reception time
uint32 time_ms          # [ms] MicoLink sensor clock
uint32 distance_mm      # [mm] Zero indicates unavailable
int32 msp_motion_x      # MSPv2 raw X motion, no scale assumed
int32 msp_motion_y      # MSPv2 raw Y motion, no scale assumed
int16 flow_vel_x        # [cm/s] MicoLink X velocity normalized to 1 m height
int16 flow_vel_y        # [cm/s] MicoLink Y velocity normalized to 1 m height
uint8 device_id         # MicoLink device ID on the wire
uint8 system_id         # MicoLink only
uint8 sequence          # MicoLink only
uint8 strength          # MicoLink only
uint8 precision         # MicoLink only
uint8 tof_status        # MicoLink only
uint8 flow_quality      # Raw quality, both protocols
uint8 flow_status       # MicoLink only
uint8 msp_range_quality # MSPv2 rangefinder quality
uint8 protocol
uint8 PROTOCOL_MICOLINK = 1
uint8 PROTOCOL_MSP = 2
