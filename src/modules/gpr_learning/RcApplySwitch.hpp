#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/rc_channels.h>

class RcApplySwitch
{
public:
	static constexpr unsigned ChannelIndex = 9; // RC channel 10
	static constexpr uint64_t TimeoutUs = 100000;

	bool update(const rc_channels_s &rc, uint64_t now, bool tracking_enabled)
	{
		if (!tracking_enabled || rc.signal_lost || rc.channel_count <= ChannelIndex
		    || rc.timestamp == 0 || rc.timestamp > now || now - rc.timestamp > TimeoutUs) {
			_low_seen = false;
			return false;
		}

		const float position = rc.channels[ChannelIndex];

		if (!std::isfinite(position)) {
			_low_seen = false;
			return false;
		}

		// Require a deliberate low-to-high movement after startup or a signal outage.
		if (position <= -0.5f) {
			_low_seen = true;
		}

		return _low_seen && (position >= 0.5f);
	}

private:
	bool _low_seen{false};
};
