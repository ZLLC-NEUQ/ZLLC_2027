#pragma once

#include <math.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/mtf02p.h>
#include <uORB/topics/sensor_optical_flow.h>

// Only MSPv2 has been calibrated on this installation. Wire order is already
// PX4 optical flow (+X for left, +Y for forward). Do not convert to body velocity here.
class MspAiding
{
public:
	enum Mode : int32_t { Disabled = 0, Range = 1, RangeAndFlow = 2 };

	struct Output {
		distance_sensor_s range{};
		sensor_optical_flow_s flow{};
		bool range_ready{};
		bool flow_ready{};
	};

	void configure(int32_t mode, float rad_count, uint32_t range_id, uint32_t flow_id)
	{
		_mode = (mode == Range || mode == RangeAndFlow) ? mode : Disabled;
		_rad_count = rad_count;
		_range_id = range_id;
		_flow_id = flow_id;
		reset_timing();
		_period_us = NominalPeriodUs;
	}

	int32_t mode() const { return _mode; }
	float rad_count() const { return _rad_count; }

	void reset_timing()
	{
		_last = 0;
		_flow_enabled = false;
	}

	void convert(const mtf02p_s &sample, Output &out)
	{
		out = {};

		if (_mode == Disabled || sample.protocol != mtf02p_s::PROTOCOL_MSP
		    || !sample.timestamp_sample || !sample.msp_range_quality
		    || sample.distance_mm < RangeMinMm || sample.distance_mm > RangeMaxMm) {
			reset_timing();
			return;
		}

		distance_sensor_s &range = out.range;
		range.timestamp = sample.timestamp_sample;
		range.device_id = _range_id;
		range.min_distance = RangeMinMm * 0.001f;
		range.max_distance = RangeMaxMm * 0.001f;
		range.current_distance = sample.distance_mm * 0.001f;
		range.signal_quality = (sample.msp_range_quality * 100U + 254U) / 255U;
		range.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
		range.type = distance_sensor_s::MAV_DISTANCE_SENSOR_LASER;
		range.mode = distance_sensor_s::MODE_ENABLED;
		range.h_fov = range.v_fov = 0.034906585f; // MTF-02P full ToF field of view, 2 degrees.
		out.range_ready = true;

		if (_mode != RangeAndFlow || sample.distance_mm <= FlowMinMm
		    || (!_flow_enabled && sample.distance_mm <= FlowStartMm) || !sample.flow_quality
		    || !isfinite(_rad_count) || _rad_count < 0.0001f || _rad_count > 0.02f) {
			reset_timing();
			return;
		}

		// No sensor clock in MSPv2. Reject gaps, and filter the 5 ms serial polling jitter.
		const uint64_t dt = sample.timestamp_sample - _last;
		const bool first = !_last;
		_last = sample.timestamp_sample;

		if (first || dt < MinIntervalUs || dt > MaxIntervalUs) {
			if (sample.distance_mm <= FlowStartMm) {
				reset_timing();
			}

			return;
		}

		_period_us += (static_cast<float>(dt) - _period_us) / 16.f;
		const float x = static_cast<float>(sample.msp_motion_x) * _rad_count;
		const float y = static_cast<float>(sample.msp_motion_y) * _rad_count;
		const float limit = MaxRate * _period_us * 1e-6f;

		if (x * x + y * y > limit * limit) {
			reset_timing();
			return;
		}

		// Hysteresis starts only after a complete valid interval above 10 cm.
		_flow_enabled = true;
		sensor_optical_flow_s &flow = out.flow;
		flow.timestamp_sample = sample.timestamp_sample;
		flow.timestamp = sample.timestamp;
		flow.device_id = _flow_id;
		flow.pixel_flow[0] = x;
		flow.pixel_flow[1] = y;
		flow.delta_angle[0] = flow.delta_angle[1] = flow.delta_angle[2] = NAN;
		flow.delta_angle_available = false; // PX4 supplies synchronized gyro data.
		flow.distance_m = range.current_distance;
		flow.distance_available = true;
		flow.integration_timespan_us = static_cast<uint32_t>(_period_us + 0.5f);
		flow.quality = sample.flow_quality;
		flow.max_flow_rate = MaxRate;
		flow.min_ground_distance = FlowMinMm * 0.001f;
		flow.max_ground_distance = range.max_distance;
		out.flow_ready = true;
	}

private:
	static constexpr uint32_t RangeMinMm = 20;
	static constexpr uint32_t FlowMinMm = 80;
	static constexpr uint32_t FlowStartMm = 100;
	bool _flow_enabled{false};
	static constexpr uint32_t RangeMaxMm = 6000;
	static constexpr float MaxRate = 7.f; // 7 m/s at 1 m.
	static constexpr float NominalPeriodUs = 20740.f; // measured on this module
	static constexpr uint32_t MinIntervalUs = 12000;
	static constexpr uint32_t MaxIntervalUs = 32000;
	int32_t _mode{Disabled};
	float _rad_count{};
	uint32_t _range_id{};
	uint32_t _flow_id{};
	uint64_t _last{};
	float _period_us{NominalPeriodUs};
};
