#include "../MicoLink.hpp"
#include <cassert>
#include <array>

struct Report {
	uint32_t time_ms, distance_mm;
	int16_t flow_vel_x, flow_vel_y;
	uint8_t device_id, system_id, sequence, strength, precision, tof_status, flow_quality, flow_status;
};

int main()
{
	// Synthetic independent vector including an embedded header and signed limits.
	const std::array<uint8_t, 27> frame = {
		0xef, 1, 2, 0x51, 0xff, 20, 0x67, 0x45, 0x23, 0xf1, 0xd2, 4, 0, 0,
		7, 8, 9, 0xef, 0, 0x80, 0xff, 0x7f, 201, 3, 0, 0, 0xbd
	};
	MicoLink parser;
	Report m{};
	auto feed = [&](const uint8_t *data, size_t n) {
		unsigned count = 0;

		for (size_t i = 0; i < n; ++i) {
			count += parser.feed(data[i], m);
		}

		return count;
	};

	for (size_t i = 0; i < frame.size(); ++i) {
		assert(feed(frame.data(), i) == 0);
		assert(feed(frame.data() + i, frame.size() - i) == 1);
	}

	assert(m.device_id == 1 && m.system_id == 2 && m.sequence == 255);
	assert(m.time_ms == 0xf1234567 && m.distance_mm == 1234);
	assert(m.strength == 7 && m.precision == 8 && m.tof_status == 9);
	assert(m.flow_vel_x == -32768 && m.flow_vel_y == 32767);
	assert(m.flow_quality == 201 && m.flow_status == 3);

	for (size_t i = 0; i < frame.size(); ++i) {
		auto bad = frame;
		bad[i] ^= 1;
		assert(feed(bad.data(), bad.size()) == 0);
		assert(feed(frame.data(), frame.size()) == 1);
		assert(feed(frame.data(), i) == 0);
		assert(feed(frame.data() + i + 1, frame.size() - i - 1) == 0);
		assert(feed(frame.data(), frame.size()) == 1);
	}

	assert(parser.checksum_errors > 0);
	auto unavailable = frame;
	unavailable[10] = unavailable[11] = 0;
	unavailable.back() = 0xe7;
	assert(feed(unavailable.data(), unavailable.size()) == 1);
	assert(m.distance_mm == 0);
}
