#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/gpr_phase_state.h>
#include <uORB/topics/rc_channels.h>

class RcApplySwitch
{
public:
	static constexpr unsigned ChannelIndex = 9; // RC channel 10
	static constexpr uint64_t TimeoutUs = 100000;
	static constexpr uint64_t ConfirmUs = 50000;

	uint8_t update(const rc_channels_s &rc, uint64_t now, bool tracking_enabled)
	{
		using Mode = gpr_phase_state_s;

		if (!tracking_enabled || rc.signal_lost || rc.channel_count <= ChannelIndex
		    || rc.timestamp == 0 || rc.timestamp > now || now - rc.timestamp > TimeoutUs
		    || !std::isfinite(rc.channels[ChannelIndex])) {
			_low_seen = false;
			_last_frame = 0;
			return clear_mode();
		}

		// A scheduling pause must not hide an entire RC outage.
		if (_last_frame && (rc.timestamp < _last_frame || rc.timestamp - _last_frame > TimeoutUs)) {
			_low_seen = false;
			clear_mode();
		}

		_last_frame = rc.timestamp;
		const float position = rc.channels[ChannelIndex];

		if (position <= -0.5f) {
			_low_seen = true;
			return clear_mode();
		}

		if (!_low_seen) {
			return Mode::MODE_OFF;
		}

		const uint8_t request = position >= 0.5f ? Mode::MODE_ROLL_PITCH : Mode::MODE_PITCH;

		// Reductions are immediate. Increases require fresh RC frames in one band;
		// repeated polling of a single frame must never complete a transition.
		if (request <= _mode) {
			_mode = request;
			_pending = Mode::MODE_OFF;

		} else if (_pending != request || rc.timestamp < _pending_since) {
			_pending = request;
			_pending_since = rc.timestamp;

		} else if (rc.timestamp - _pending_since >= ConfirmUs) {
			_mode = request;
			_pending = Mode::MODE_OFF;
		}

		return _mode;
	}

private:
	uint8_t clear_mode()
	{
		_mode = gpr_phase_state_s::MODE_OFF;
		_pending = gpr_phase_state_s::MODE_OFF;
		return _mode;
	}

	uint64_t _last_frame{0};
	uint64_t _pending_since{0};
	uint8_t _mode{gpr_phase_state_s::MODE_OFF};
	uint8_t _pending{gpr_phase_state_s::MODE_OFF};
	bool _low_seen{false};
};
