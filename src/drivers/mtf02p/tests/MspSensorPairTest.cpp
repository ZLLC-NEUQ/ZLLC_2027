#include "../MspSensorPair.hpp"
#include "../MicoLink.hpp"
#include <uORB/topics/mtf02p.h>

#include <array>
#include <cassert>
#include <cstdio>
#include <fstream>

int main(int argc, char **argv)
{
	// Actual MTF-02P UART4 stream. Only quality and the flow CRC vary across these eight samples.
	const std::array<uint8_t, 32> pair = {
		0x24, 0x58, 0x3c, 0, 2, 0x1f, 9, 0, 0x61, 0, 0, 0, 0, 0, 0, 0, 0, 0x7f,
		0x24, 0x58, 0x3c, 0, 1, 0x1f, 5, 0, 0xff, 0x14, 0, 0, 0, 0xff
	};
	const uint8_t quality_crc[][2] = {
		{97, 0x7f}, {96, 0x48}, {96, 0x48}, {96, 0x48},
		{97, 0x7f}, {97, 0x7f}, {98, 0x26}, {98, 0x26}
	};
	MspSensorPair parser;
	mtf02p_s m{};
	uint64_t now_us = 0;
	auto feed = [&](const uint8_t *data, size_t len) {
		unsigned count = 0;

		for (size_t i = 0; i < len; ++i) {
			count += parser.feed(data[i], now_us, m);
		}

		return count;
	};

	for (const auto &sample : quality_crc) {
		auto block = pair;
		block[8] = sample[0];
		block[17] = sample[1];
		now_us += 20000;
		assert(feed(block.data(), block.size()) == 1);
		assert(m.flow_quality == sample[0] && !m.msp_motion_x && !m.msp_motion_y);
		assert(m.msp_range_quality == 255 && m.distance_mm == 20);
	}

	assert(parser.checksum_errors == 0);
	puts("QGC capture: 256 bytes, 8 reports, 0 CRC errors");

	for (size_t i = 0; i < pair.size(); ++i) {
		// Every possible read split, one-byte corruption and one-byte loss.
		assert(feed(pair.data(), i) == 0);
		now_us += 5000;
		assert(feed(pair.data() + i, pair.size() - i) == 1);
		auto bad = pair;
		bad[i] ^= 1;
		assert(feed(bad.data(), bad.size()) == 0);
		assert(feed(pair.data(), pair.size()) == 1);
		assert(feed(pair.data(), i) == 0);
		assert(feed(pair.data() + i + 1, pair.size() - i - 1) == 0);
		assert(feed(pair.data(), pair.size()) == 1);
	}

	assert(parser.checksum_errors > 0);
	assert(feed(pair.data(), 18) == 0);
	now_us += 20000;
	assert(feed(pair.data() + 18, 14) == 0);
	assert(feed(pair.data(), pair.size()) == 1);

	const uint8_t motion[] = {
		0x24, 0x58, 0x3c, 0, 2, 0x1f, 9, 0, 0xe9, 0x90, 0xee, 0xfe, 0xff, 0x78, 0x56, 0x34, 0x12, 0xf1,
		0x24, 0x58, 0x3c, 0, 1, 0x1f, 5, 0, 0x2a, 0xff, 0xff, 0xff, 0xff, 0x29
	};
	m.flow_vel_x = 42;
	assert(feed(motion, sizeof(motion)) == 1);
	assert(m.msp_motion_x == -70000 && m.msp_motion_y == 0x12345678);
	assert(m.flow_quality == 233 && m.msp_range_quality == 42 && m.distance_mm == 0);
	assert(m.flow_vel_x == 0);

	if (argc == 2) {
		// Replay the second capture, beginning mid-frame, with varying read boundaries.
		std::ifstream file(argv[1], std::ios::binary);
		assert(file.good());
		MspSensorPair replay;
		MicoLink mico;
		unsigned reports = 0;
		unsigned bytes = 0;
		char ch;

		while (file.get(ch)) {
			if (bytes % 13 == 0) {
				now_us += 5000;
			}

			++bytes;
			assert(!mico.feed(static_cast<uint8_t>(ch), m));

			if (replay.feed(static_cast<uint8_t>(ch), now_us, m)) {
				++reports;
				assert(m.distance_mm == 20 && m.msp_range_quality == 255);
				assert(m.flow_quality >= 96 && m.flow_quality <= 98);
				assert(!m.msp_motion_x && !m.msp_motion_y);
			}
		}

		assert(bytes == 388 && reports == 12 && replay.checksum_errors == 0);
		printf("COM3 capture: %u bytes, %u reports, 0 CRC errors\n", bytes, reports);
	}
}
