// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <drivers/drv_hrt.h>
#include <uORB/topics/battery_status.h>
#include <math.h>

// Count fresh BAT1 samples, not commander iterations. Once tripped, even
// voltage recovery, loss of telemetry or ground contact cannot cancel landing.
class PackVoltageLand
{
public:
	bool triggered() const { return _latched; }

	bool update(hrt_abstime now, bool armed, bool airborne, float threshold, const battery_status_s &pack)
	{
		using namespace time_literals;
		constexpr hrt_abstime MaxSampleGap = 250_ms;

		if (!armed) {
			_latched = false;
		}

		if (_latched) {
			return true;
		}

		if (!armed || !airborne || !PX4_ISFINITE(threshold) || threshold <= 0.f
		    || !pack.connected || pack.id != 1 || pack.source != pack.SOURCE_POWER_MODULE
		    || !pack.timestamp || pack.timestamp > now || now - pack.timestamp > MaxSampleGap
		    || !PX4_ISFINITE(pack.voltage_v) || pack.voltage_v <= 0.f || pack.voltage_v >= threshold) {
			_start = _last = 0;
			return false;
		}

		if (!_start || pack.timestamp < _last || pack.timestamp - _last > MaxSampleGap) {
			_start = pack.timestamp;
		}

		_last = pack.timestamp;
		_latched = _last - _start > 1_s;
		return _latched;
	}

private:
	hrt_abstime _start{};
	hrt_abstime _last{};
	bool _latched{false};
};
