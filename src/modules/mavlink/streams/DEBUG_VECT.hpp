/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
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

#ifndef DEBUG_VECT_HPP
#define DEBUG_VECT_HPP

#include <uORB/topics/baro_thrust_compensation.h>
#include <uORB/topics/debug_vect.h>
#include <uORB/topics/vehicle_air_data.h>

#if defined(CONFIG_DRIVERS_MTF02P)
#include <uORB/topics/mtf02p.h>
#endif

class MavlinkStreamDebugVect : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamDebugVect(mavlink); }

	static constexpr const char *get_name_static() { return "DEBUG_VECT"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_DEBUG_VECT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		constexpr unsigned packet_size = MAVLINK_MSG_ID_DEBUG_VECT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
		unsigned size = (_debug_sub.advertised() ? packet_size : 0) + (_baro_correction_sub.advertised() ? packet_size : 0);
#if defined(CONFIG_DRIVERS_MTF02P)

		if (_mavlink->is_usb_uart() && _mtf_sub.advertised()) {
			size += 2 * packet_size; // motion/range and quality
		}

#endif
		return size;
	}

private:
	explicit MavlinkStreamDebugVect(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _debug_sub{ORB_ID(debug_vect)};
	uORB::Subscription _air_data_sub{ORB_ID(vehicle_air_data)};
	uORB::Subscription _baro_correction_sub{ORB_ID(baro_thrust_compensation)};
	baro_thrust_compensation_s _baro_correction{};

#if defined(CONFIG_DRIVERS_MTF02P)
	uORB::Subscription _mtf_sub {ORB_ID(mtf02p)};

	bool sendMtf02p()
	{
		mtf02p_s sample{};

		if (!_mavlink->is_usb_uart() || !_mtf_sub.update(&sample)) {
			return false;
		}

		const hrt_abstime age = hrt_elapsed_time(&sample.timestamp_sample);

		if (!sample.timestamp_sample || age > 500000) { // Skip a cached report on USB reconnect.
			return false;
		}

		// QGC 5.1.5 separates DEBUG_VECT by name. Never label unscaled MSP counts as velocity.
		mavlink_debug_vect_t motion{};
		motion.time_usec = sample.timestamp_sample;

		if (sample.protocol == mtf02p_s::PROTOCOL_MSP) {
			memcpy(motion.name, "MTF02P", sizeof("MTF02P"));
			motion.x = static_cast<float>(sample.msp_motion_x);
			motion.y = static_cast<float>(sample.msp_motion_y);

		} else if (sample.protocol == mtf02p_s::PROTOCOL_MICOLINK) {
			memcpy(motion.name, "MTF_MICO", sizeof("MTF_MICO"));
			motion.x = sample.flow_vel_x;
			motion.y = sample.flow_vel_y;

		} else {
			return false;
		}

		motion.z = static_cast<float>(sample.distance_mm);

		mavlink_debug_vect_t quality{};
		quality.time_usec = sample.timestamp_sample;
		memcpy(quality.name, "MTF_QUAL", sizeof("MTF_QUAL"));
		quality.x = sample.flow_quality;
		quality.y = sample.protocol == mtf02p_s::PROTOCOL_MSP ? sample.msp_range_quality : sample.strength;
		quality.z = static_cast<float>(age) * 1e-3f; // ms since UART sample at transmit time

		mavlink_msg_debug_vect_send_struct(_mavlink->get_channel(), &motion);
		mavlink_msg_debug_vect_send_struct(_mavlink->get_channel(), &quality);
		return true;
	}
#endif

	bool send() override
	{
		bool sent = sendDebugVector();
		sent |= sendBaroComparison();
#if defined(CONFIG_DRIVERS_MTF02P)
		sent |= sendMtf02p();
#endif
		return sent;
	}

	bool sendDebugVector()
	{
		debug_vect_s debug;

		if (_debug_sub.update(&debug)) {
			mavlink_debug_vect_t msg{};
			msg.time_usec = debug.timestamp;
			memcpy(msg.name, debug.name, sizeof(msg.name));
			msg.name[sizeof(msg.name) - 1] = '\0'; // enforce null termination
			msg.x = debug.x;
			msg.y = debug.y;
			msg.z = debug.z;

			mavlink_msg_debug_vect_send_struct(_mavlink->get_channel(), &msg);

			return true;
		}

		return false;
	}
	bool sendBaroComparison()
	{
		vehicle_air_data_s air_data{};

		if (!_air_data_sub.update(&air_data)) {
			return false;
		}

		// The sensor publisher sends the correction before the raw sample, with identical timestamps.
		while (_baro_correction.timestamp < air_data.timestamp && _baro_correction_sub.update(&_baro_correction)) {}

		if (_baro_correction.timestamp != air_data.timestamp
		    || _baro_correction.timestamp_sample != air_data.timestamp_sample
		    || _baro_correction.baro_device_id != air_data.baro_device_id
		    || !PX4_ISFINITE(air_data.baro_alt_meter) || !PX4_ISFINITE(_baro_correction.corrected_altitude_m)) {
			return false;
		}

		mavlink_debug_vect_t msg{};
		msg.time_usec = air_data.timestamp_sample;
		memcpy(msg.name, "BaroAlt", sizeof("BaroAlt"));
		msg.x = air_data.baro_alt_meter;
		msg.y = _baro_correction.corrected_altitude_m;
		msg.z = msg.y - msg.x;
		mavlink_msg_debug_vect_send_struct(_mavlink->get_channel(), &msg);

		return true;
	}
};

#endif // DEBUG_VECT_HPP
