#pragma once

#include <stdint.h>
#include <string.h>

// MicoLink range + flow (0x51), little endian. Keep partial frames across reads.
class MicoLink
{
public:
	template<typename Report>
	bool feed(uint8_t byte, Report &out)
	{
		if (_used == 0 && byte != Header) {
			return false;
		}

		_buf[_used++] = byte;

		// After a dropped byte, a candidate header can be inside the previous frame.
		while (_used >= HeaderSize) {
			if (_buf[3] != MessageId || _buf[5] != PayloadSize) {
				resync();
				continue;
			}

			if (_used < sizeof(_buf)) {
				return false;
			}

			uint8_t sum = 0;

			for (unsigned i = 0; i < sizeof(_buf) - 1; ++i) {
				sum += _buf[i];
			}

			if (sum != _buf[sizeof(_buf) - 1]) {
				++checksum_errors;
				resync();
				continue;
			}

			out = {};
			out.device_id = _buf[1];
			out.system_id = _buf[2];
			out.sequence = _buf[4];
			const uint8_t *p = &_buf[HeaderSize];
			out.time_ms = read32(p);
			out.distance_mm = read32(p + 4);
			out.strength = p[8];
			out.precision = p[9];
			out.tof_status = p[10];
			out.flow_vel_x = static_cast<int16_t>(read16(p + 12));
			out.flow_vel_y = static_cast<int16_t>(read16(p + 14));
			out.flow_quality = p[16];
			out.flow_status = p[17];
			_used = 0;
			return true;
		}

		return false;
	}

	uint32_t checksum_errors{};

private:
	static constexpr uint8_t Header = 0xef;
	static constexpr uint8_t MessageId = 0x51;
	static constexpr unsigned HeaderSize = 6;
	static constexpr unsigned PayloadSize = 20;
	uint8_t _buf[HeaderSize + PayloadSize + 1] {};
	unsigned _used{};

	static uint16_t read16(const uint8_t *p)
	{
		return p[0] | (uint16_t(p[1]) << 8);
	}

	static uint32_t read32(const uint8_t *p)
	{
		return read16(p) | (uint32_t(read16(p + 2)) << 16);
	}

	void resync()
	{
		unsigned i = 1;

		while (i < _used && _buf[i] != Header) {
			++i;
		}

		_used -= i;
		memmove(_buf, _buf + i, _used);
	}
};
