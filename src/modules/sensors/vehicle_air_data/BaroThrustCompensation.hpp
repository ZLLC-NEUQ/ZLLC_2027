/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <cstdint>

#include <lib/mathlib/math/Limits.hpp>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <px4_platform_common/defines.h>

namespace sensors
{

class BaroThrustCompensation
{
public:
	struct Sample {
		uint64_t timestamp{};
		float motor_signal{};
		float pressure_bias_pa{};
	};

	static constexpr unsigned max_motor_count = 12;

	// The calibrated input is the mean square of the configured forward motor commands.
	static float motorSignal(const float *controls, unsigned motor_count)
	{
		if (controls == nullptr || motor_count == 0 || motor_count > max_motor_count) {
			return NAN;
		}

		float sum = 0.f;

		for (unsigned i = 0; i < motor_count; ++i) {
			if (!PX4_ISFINITE(controls[i])) {
				return NAN;
			}

			const float command = math::constrain(controls[i], 0.f, 1.f);
			sum += command * command;
		}

		return sum / static_cast<float>(motor_count);
	}

	void update(uint64_t timestamp, float motor_signal, float coefficient_pa,
		    float limit_pa, uint64_t time_constant_us)
	{
		if (timestamp == 0 || !PX4_ISFINITE(motor_signal) || motor_signal < 0.f || motor_signal > 1.f
		    || !PX4_ISFINITE(coefficient_pa) || !PX4_ISFINITE(limit_pa) || limit_pa < 0.f) {
			reset();
			return;
		}

		if (timestamp <= _last_motor_timestamp) {
			return;
		}

		const uint64_t dt = timestamp - _last_motor_timestamp;
		const float pressure_bias_pa = math::constrain(coefficient_pa * motor_signal, -limit_pa, limit_pa);

		if (_last_motor_timestamp == 0 || dt > max_motor_age_us) {
			reset();
			_bias_filter.reset(pressure_bias_pa);

		} else if (time_constant_us == 0) {
			_bias_filter.reset(pressure_bias_pa);

		} else {
			_bias_filter.setParameters(dt, time_constant_us);
			_bias_filter.update(pressure_bias_pa);
		}

		_history[_next] = Sample{timestamp, motor_signal, _bias_filter.getState()};
		_next = (_next + 1) % history_length;
		_last_motor_timestamp = timestamp;
	}

	bool estimateAt(uint64_t timestamp, Sample &sample) const
	{
		for (unsigned i = 1; i <= history_length; ++i) {
			const Sample &candidate = _history[(_next + history_length - i) % history_length];

			if (candidate.timestamp != 0 && candidate.timestamp <= timestamp) {
				if (timestamp - candidate.timestamp > max_motor_age_us) {
					return false;
				}

				sample = candidate;
				return true;
			}
		}

		return false;
	}

	void reset()
	{
		if (_last_motor_timestamp != 0) {
			for (Sample &sample : _history) {
				sample = {};
			}

			_next = 0;
			_last_motor_timestamp = 0;
			_bias_filter.reset(0.f);
		}
	}

private:
	// Keep enough command history to bracket the averaged barometer sample timestamp.
	static constexpr unsigned history_length = 16;
	static constexpr uint64_t max_motor_age_us = 100000;

	Sample _history[history_length] {};
	unsigned _next{0};
	uint64_t _last_motor_timestamp{0};
	AlphaFilter<float> _bias_filter{};
};

} // namespace sensors
