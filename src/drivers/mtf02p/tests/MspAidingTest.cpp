#include "../MspAiding.hpp"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <initializer_list>
#include <climits>

int main(int argc, char **argv)
{
	MspAiding aid;
	mtf02p_s m{};
	m.protocol = mtf02p_s::PROTOCOL_MSP;
	m.distance_mm = 350;
	m.msp_motion_x = 2;
	m.msp_motion_y = -4;
	m.flow_quality = 120;
	m.msp_range_quality = 255;
	MspAiding::Output o;
	auto step = [&](unsigned us = 20000) {
		m.timestamp_sample += us;
		m.timestamp = m.timestamp_sample + 5;
		aid.convert(m, o);
	};

	step();
	assert(!o.flow_ready && !o.range_ready);
	aid.configure(MspAiding::Range, 0.00355f, 30, 31);
	step();
	assert(!o.flow_ready && o.range_ready && o.range.device_id == 30);
	assert(o.range.orientation == distance_sensor_s::ROTATION_DOWNWARD_FACING);
	assert(o.range.signal_quality == 100 && fabsf(o.range.current_distance - 0.35f) < 1e-6f);
	aid.configure(MspAiding::RangeAndFlow, 0.00355f, 30, 31);
	step();
	assert(!o.flow_ready);
	step();
	assert(o.flow_ready && o.flow.device_id == 31);
	assert(o.flow.timestamp_sample == m.timestamp_sample && o.flow.timestamp == m.timestamp);
	assert(o.flow.quality == 120 && o.flow.distance_available && o.flow.distance_m == o.range.current_distance);
	assert(!o.flow.delta_angle_available && std::isnan(o.flow.delta_angle[0]));
	assert(fabsf(o.flow.pixel_flow[0] - 0.0071f) < 1e-6f && fabsf(o.flow.pixel_flow[1] + 0.0142f) < 1e-6f);
	step(0);
	assert(!o.flow_ready);
	step(42000);
	assert(!o.flow_ready);
	step(21000);
	assert(o.flow_ready);
	m.distance_mm = 20;
	step();
	assert(o.range_ready && !o.flow_ready);
	m.distance_mm = 79;
	step();
	assert(o.range_ready && !o.flow_ready);

	for (unsigned mm : {80U, 90U, 100U}) {
		m.distance_mm = mm;
		step();
		step();
		assert(o.range_ready && !o.flow_ready);
	}

	m.distance_mm = 101;
	step();
	assert(o.range_ready && !o.flow_ready);
	m.distance_mm = 95;
	step();
	assert(o.range_ready && !o.flow_ready);
	m.distance_mm = 101;
	step();
	assert(o.range_ready && !o.flow_ready);
	step();
	assert(o.flow_ready);
	m.distance_mm = 81;
	step();
	assert(o.flow_ready);
	step(60000);
	assert(!o.flow_ready);
	step();
	assert(!o.flow_ready);
	m.distance_mm = 110;
	step();
	step();
	assert(o.flow_ready);
	m.distance_mm = 80;
	step();
	assert(o.range_ready && !o.flow_ready);
	m.distance_mm = 100;
	step();
	step();
	assert(!o.flow_ready);
	m.distance_mm = 6001;
	step();
	assert(!o.range_ready && !o.flow_ready);
	m.distance_mm = 0;
	step();
	assert(!o.range_ready && !o.flow_ready);
	m.distance_mm = 300;
	m.msp_range_quality = 0;
	step();
	assert(!o.range_ready && !o.flow_ready);
	m.msp_range_quality = 255;
	m.flow_quality = 0;
	step();
	assert(o.range_ready && !o.flow_ready);
	m.flow_quality = 100;
	m.msp_motion_x = INT32_MIN;
	step();
	step();
	assert(o.range_ready && !o.flow_ready);
	m.msp_motion_x = 0;
	m.protocol = mtf02p_s::PROTOCOL_MICOLINK;
	step();
	assert(!o.flow_ready && !o.range_ready);
	m.protocol = mtf02p_s::PROTOCOL_MSP;
	aid.configure(MspAiding::RangeAndFlow, NAN, 30, 31);
	step();
	step();
	assert(!o.flow_ready && o.range_ready);
	aid.configure(MspAiding::RangeAndFlow, 0.00355f, 30, 31);
	puts("MSP aiding unit tests passed");

	if (argc == 2) {
		FILE *fp = fopen(argv[1], "r");
		assert(fp);
		unsigned reports = 0, ranges = 0, flows = 0;
		unsigned long long t;
		int x, y, z, quality, rq;

		while (fscanf(fp, "%llu %d %d %d %d %d", &t, &x, &y, &z, &quality, &rq) == 6) {
			m.timestamp = m.timestamp_sample = t;
			m.msp_motion_x = x;
			m.msp_motion_y = y;
			m.distance_mm = z;
			m.flow_quality = quality;
			m.msp_range_quality = rq;
			aid.convert(m, o);
			++reports;
			ranges += o.range_ready;
			flows += o.flow_ready;

			if (o.flow_ready) {
				assert(o.range_ready && z > 80 && z <= 6000 && quality > 0 && rq > 0);
				assert(o.flow.integration_timespan_us < 32001 && o.flow.integration_timespan_us >= 12000);
				assert(x * o.flow.pixel_flow[0] >= 0 && y * o.flow.pixel_flow[1] >= 0);
			}
		}

		fclose(fp);
		printf("Replay: %u samples, %u range, %u flow\n", reports, ranges, flows);
		assert(reports > 0 && flows > 0 && ranges >= flows);
	}
}
