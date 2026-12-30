# Motor-thrust compensation for the selected barometer.

uint64 timestamp             # [us] Publication timestamp shared with vehicle_air_data
uint64 timestamp_sample      # [us] Barometer sample timestamp
uint32 baro_device_id        # Device ID of the selected barometer
float32 motor_signal         # Normalized motor command used to calculate the pressure bias
float32 pressure_bias_pa     # [Pa] Estimated measured-minus-reference pressure error
float32 corrected_pressure_pa # [Pa] Candidate pressure after subtracting the bias
float32 corrected_altitude_m # [m] [@frame MSL] Candidate pressure altitude
bool valid                    # Candidate correction is valid
bool applied                  # Candidate correction is used by the estimator

uint8 ORB_QUEUE_LENGTH = 4
