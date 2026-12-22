// Host-only tests. The PX4 algorithms and generated uORB structs are unmodified.
// The host runner supplies synchronous state delivery, time and the raw publisher.
#include "PhaseTracker.hpp"
#include "RcApplySwitch.hpp"
#include <lib/gpr_compensation/GprCompensator.hpp>
#include <cassert>
#include <cmath>
#include <iostream>

gpr_phase_state_s state_msg{};
gpr_gyro_raw_s raw_msg{};
uint64_t current_time = 0;

static void test_switch()
{
	RcApplySwitch sw;
	rc_channels_s rc{};
	rc.channel_count = 10;
	rc.timestamp = 1000000;
	auto frame = [&](float pos, bool enabled = true) {
		rc.timestamp += 20000;
		rc.channels[9] = pos;
		return sw.update(rc, rc.timestamp, enabled);
	};
	auto hold = [&](float x, int expected) {
		for (int i = 0; i < 6; ++i) { frame(x); }
		assert(frame(x) == expected);
	};

	hold(1.f, 0);
	hold(0.f, 0);
	assert(frame(-.5f) == 0);
	assert(frame(0.f) == 0);
	assert(sw.update(rc, rc.timestamp + 60000, true) == 0);
	assert(frame(0.f) == 0);
	assert(frame(0.f) == 0);
	assert(frame(0.f) == 1);
	assert(frame(.5f) == 1);
	assert(frame(.49f) == 1);
	hold(.5f, 2);
	assert(frame(.49f) == 1);
	assert(frame(-1.f) == 0);
	assert(frame(0.f) == 0); // brief middle transit
	assert(frame(1.f) == 0);
	hold(1.f, 2);
	assert(frame(-1.f) == 0);

	for (unsigned fault = 0; fault < 9; ++fault) {
		frame(-1.f);
		hold(1.f, 2);
		auto bad = rc;
		uint64_t now = bad.timestamp;
		switch (fault) {
		case 0: bad.signal_lost = true; break;
		case 1: bad.channel_count = 9; break;
		case 2: bad.channels[9] = NAN; break;
		case 3: bad.channels[9] = INFINITY; break;
		case 4: now += RcApplySwitch::TimeoutUs + 1; break;
		case 5: bad.timestamp = 0; break;
		case 6: bad.timestamp++; break;
		case 7: bad.timestamp += 100001; now = bad.timestamp; break;
		case 8: break; // tracking disabled
		}
		assert(sw.update(bad, now, fault != 8) == 0);
		rc.timestamp = now;
		hold(1.f, 0);
		hold(0.f, 0);
	}
	std::cout << "PASS switch: low interlock, boundaries, debounce, immediate reduction, 9 faults and recovery\n";
}

static void test_driver()
{
	using namespace gpr_config;
	for (unsigned scenario = 0; scenario < 13; ++scenario) {
		GprCompensator comp;
		sensor_gyro_fifo_s d{};
		current_time = 1000000;
		d.timestamp_sample = current_time;
		d.samples = 4;
		d.device_id = kGyroDeviceId;
		d.dt = 1000.f;
		d.scale = .001f;
		state_msg = {};
		auto &s = state_msg;
		s.timestamp = current_time;
		s.timestamp_sample = current_time - 4000;
		s.phase_anchor_timestamp = current_time - 3000;
		s.session_id = s.phase_epoch = 1;
		s.device_id = d.device_id;
		s.enabled = s.phase_initialized = s.locked = s.compensation_allowed = s.apply_enabled = true;
		s.frequency_hz = 15.f;
		s.apply_mode = 2;
		switch (scenario) {
		case 0: s.apply_mode = 0; s.apply_enabled = false; break;
		case 1: s.apply_mode = 1; break;
		case 2: break;
		case 3: s.compensation_allowed = false; break;
		case 4: s.locked = false; break;
		case 5: s.apply_mode = 3; break;
		case 6: s.enabled = false; break;
		case 7: s.timestamp -= kStateTimeoutUs + 1; break;
		case 8: s.timestamp_sample -= kObservationTimeoutUs; break;
		case 9: d.device_id++; break;
		case 10: d.dt = 625.f; break;
		case 11: s.apply_enabled = false; break;
		case 12: d.scale = 0.f; break;
		}
		raw_msg = {};
		comp.process_fifo(d);
		const unsigned expect = scenario < 3 ? scenario : 0;
		assert(raw_msg.applied_mode == expect);
		for (unsigned i = 0; i < 4; ++i) {
			assert((d.x[i] != 0) == (expect == 2));
			assert((d.y[i] != 0) == (expect != 0));
			assert(d.z[i] == 0);
		}
		if (scenario <= 2) {
			assert(raw_msg.prediction_valid);
			assert(raw_msg.raw_roll_last == 0 && raw_msg.raw_samples[3] == 0);
			assert(fabsf(raw_msg.predicted_roll_last) > .001f);
			assert(fabsf(raw_msg.predicted[3]) > .001f);
			current_time += 10000;
			s.timestamp = s.timestamp_sample = d.timestamp_sample = current_time;
			d.samples = 1;
			d.x[0] = d.y[0] = 0;
			comp.process_fifo(d);
			assert(d.x[0] == 0 && d.y[0] == 0 && raw_msg.applied_mode == 0);
		}
	}
	std::cout << "PASS FIFO: 13 scenarios, multi-sample, wrong IMU/rate, lock, stale data, invalid mode, gap\n";
}

static void replay()
{
	PhaseTracker tracker;
	assert(tracker.init());
	GprCompensator drivers[3], switched;
	RcApplySwitch selector;
	rc_channels_s rc{};
	rc.channel_count = 10;
	unsigned mixed_count[3]{};
	sensor_gyro_fifo_s d{};
	d.samples = 1;
	d.device_id = gpr_config::kGyroDeviceId;
	d.dt = 1000.f;
	unsigned total = 0, applied = 0, changed_x = 0, changed_y = 0;
	while (std::cin >> d.timestamp_sample >> d.scale >> d.x[0] >> d.y[0] >> d.z[0]) {
		current_time = d.timestamp_sample;
		state_msg = tracker.state();
		state_msg.timestamp = current_time;
		state_msg.device_id = d.device_id;
		state_msg.session_id = 1;
		state_msg.enabled = true;
		auto a = d, b = d, c = d;
		sensor_gyro_fifo_s *out[] = {&a, &b, &c};
		for (unsigned mode = 0; mode < 3; mode++) {
			state_msg.apply_enabled = mode != 0;
			state_msg.apply_mode = mode;
			drivers[mode].process_fifo(*out[mode]);
			assert(raw_msg.timestamp_sample == current_time);
			assert(raw_msg.raw_samples[0] == d.y[0] && raw_msg.raw_roll_last == d.x[0]);
			const unsigned expected = state_msg.compensation_allowed && raw_msg.prediction_valid ? mode : 0;
			assert(raw_msg.applied_mode == expected);
			assert(out[mode]->z[0] == d.z[0]);
			const int x = expected == 2 ? lroundf(d.x[0] - raw_msg.predicted_roll_last / d.scale) : d.x[0];
			const int y = expected ? lroundf(d.y[0] - raw_msg.predicted[0] / d.scale) : d.y[0];
			assert(out[mode]->x[0] == x && out[mode]->y[0] == y);
		}
		assert(a.x[0] == b.x[0] && b.y[0] == c.y[0]);

		// Use one continuous driver across RC changes, retaining the same phase.
		const float sequence[] = {-1.f, 0.f, 1.f, 0.f, -1.f, 1.f};
		if (total % 20 == 0) {
			rc.timestamp = current_time;
			rc.channels[9] = sequence[(total / 800) % 6];
			rc.signal_lost = (total % 4800) == 4700;
		}
		const unsigned selected = selector.update(rc, current_time, true);
		state_msg.apply_enabled = selected != 0;
		state_msg.apply_mode = selected;
		auto mixed = d;
		switched.process_fifo(mixed);
		assert(mixed.x[0] == out[selected]->x[0] && mixed.y[0] == out[selected]->y[0]);
		assert(mixed.z[0] == d.z[0]);
		assert(raw_msg.applied_mode == (state_msg.compensation_allowed && raw_msg.prediction_valid ? selected : 0));
		mixed_count[raw_msg.applied_mode]++;
		changed_x += c.x[0] != a.x[0];
		changed_y += c.y[0] != a.y[0];
		applied += state_msg.compensation_allowed && raw_msg.prediction_valid;
		assert(tracker.update(raw_msg));
		total++;
	}
	if (total) {
		assert(changed_x > 0 && changed_y > 0);
		assert(mixed_count[0] && mixed_count[1] && mixed_count[2]);
		std::cout << "PASS continuous simulated CH10 switching, applied 0/1/2 counts "
			  << mixed_count[0] << "/" << mixed_count[1] << "/" << mixed_count[2] << "\n";
		std::cout << "PASS A/B/C replay: " << total << " samples per mode, " << applied
			  << " eligible, X changed " << changed_x << ", Y changed " << changed_y
			  << ", identical Pitch B/C, unchanged Yaw and baseline\n";
	}
}

int main()
{
	test_switch();
	test_driver();
	replay();
}
