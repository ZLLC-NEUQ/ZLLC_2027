#pragma once

#include <lib/rc/common_rc.h>
#include <string.h>

// MTF-02P sends adjacent native MSPv2 messages: 0x1f02 flow, then 0x1f01 range.
// They have no shared sequence number. Never combine separately cached readings.
class MspSensorPair
{
public:
	template<typename Report>
	bool feed(uint8_t byte, uint64_t now_us, Report &out)
	{
		if (_used && now_us - _last_byte_us > MaxGapUs) {
			_used = 0;
		}

		if (!_used && byte != '$') {
			return false;
		}

		_last_byte_us = now_us;
		_buf[_used++] = byte;

		if (_used < sizeof(_buf)) {
			return false;
		}

		uint8_t *const flow = _buf;
		uint8_t *const range = _buf + FlowSize;

		if (memcmp(flow, FlowHeader, HeaderSize) == 0 && memcmp(range, RangeHeader, HeaderSize) == 0) {
			const bool flow_ok = valid_crc(flow, FlowSize);
			const bool range_ok = valid_crc(range, RangeSize);
			checksum_errors += !flow_ok + !range_ok;

			if (flow_ok && range_ok) {
				const int32_t distance = read_i32(range + HeaderSize + 1);
				out = {};
				out.distance_mm = distance > 0 ? static_cast<uint32_t>(distance) : 0;
				out.msp_range_quality = range[HeaderSize];
				out.flow_quality = flow[HeaderSize];
				out.msp_motion_x = read_i32(flow + HeaderSize + 1);
				out.msp_motion_y = read_i32(flow + HeaderSize + 5);
				_used = 0;
				return true;
			}
		}

		// Preserve the next possible start, including after a dropped byte.
		unsigned i = 1;

		while (i < _used && _buf[i] != '$') {
			++i;
		}

		_used -= i;
		memmove(_buf, _buf + i, _used);
		return false;
	}

	uint32_t checksum_errors{};

private:
	static constexpr uint64_t MaxGapUs = 15000; // Shorter than one nominal 50 Hz cycle.
	static constexpr unsigned HeaderSize = 8;
	static constexpr uint8_t FlowHeader[HeaderSize] = {'$', 'X', '<', 0, 2, 0x1f, 9, 0};
	static constexpr uint8_t RangeHeader[HeaderSize] = {'$', 'X', '<', 0, 1, 0x1f, 5, 0};
	static constexpr unsigned FlowSize = HeaderSize + 9 + 1;
	static constexpr unsigned RangeSize = HeaderSize + 5 + 1;

	static bool valid_crc(uint8_t *frame, unsigned size)
	{
		// Exclude the three-byte prefix and trailing checksum.
		return crc8_dvb_s2_buf(frame + 3, size - 4) == frame[size - 1];
	}

	static int32_t read_i32(const uint8_t *p)
	{
		return static_cast<int32_t>(uint32_t(p[0]) | (uint32_t(p[1]) << 8)
					    | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24));
	}

	uint64_t _last_byte_us{};
	uint8_t _buf[FlowSize + RangeSize] {};
	unsigned _used{};
};
