#include "GprCompensator.hpp"
#include "GprConfig.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <lib/mathlib/math/Limits.hpp>
#include <math.h>
#include <cstdint>

using namespace gpr_config;

void GprCompensator::reset()
{
	_blocked_epoch = _state.phase_epoch;
	_phase_epoch = 0;
	_phase_valid = false;
	_last_sample_timestamp = 0;
	_correction_id = _state.correction_id;
	// 不触及 PX4Gyroscope 的 _last_sample：梯形积分必须沿用上一次实际发布值。
}

void GprCompensator::update_state()
{
	if (_state_sub.update(&_state)) {
		if (_state.session_id != _session_id) {
			reset();
			_session_id = _state.session_id;
			_blocked_epoch = 0;
			_last_fifo_timestamp = 0;
		}

		if (!_state.enabled || !_state.phase_initialized) {
			reset();
		}
	}
}

bool GprCompensator::advance_phase(uint64_t timestamp_sample)
{
	if (!_state.phase_initialized || _state.phase_epoch == _blocked_epoch) {
		return false;
	}

	if (!_phase_valid || _phase_epoch != _state.phase_epoch) {
		// 初次对齐的相位和时间是不可拆开的锚点；不能把发布时间作为相位时间。
		if (timestamp_sample < _state.phase_anchor_timestamp) {
			return false;
		}

		const float elapsed = (timestamp_sample - _state.phase_anchor_timestamp) * 1e-6f;
		_phase_rad = fmodf(_state.phase_anchor_rad + kTwoPi * _state.frequency_hz * elapsed, kTwoPi);
		_phase_epoch = _state.phase_epoch;
		_correction_id = _state.correction_id;
		_phase_valid = true;

	} else {
		const float dt = (timestamp_sample - _last_sample_timestamp) * 1e-6f;
		const float step = kTwoPi * _state.frequency_hz * dt;
		float correction = 0.f;

		if (_state.correction_id != _correction_id) {
			// 每个校正代号最多使用一次，心跳重发不重复扣加相位。
			_correction_id = _state.correction_id;

			if (timestamp_sample >= _state.correction_timestamp
			    && timestamp_sample - _state.correction_timestamp <= kObservationTimeoutUs) {
				const float limit = math::min(offline_gpr::kPhaseCorrectionMaxRad,
							     step * offline_gpr::kPhaseStepCorrectionFraction);
				correction = math::constrain(offline_gpr::kPhaseCorrectionGain * _state.phase_error_rad, -limit, limit);
			}
		}

		// 校正幅度小于本次推进量，保持相位正向推进；只在求值坐标中折回一个周期。
		_phase_rad += step + correction;

		if (_phase_rad >= kTwoPi) {
			_phase_rad = fmodf(_phase_rad, kTwoPi);
		}
	}

	_last_sample_timestamp = timestamp_sample;
	return true;
}

void GprCompensator::process_fifo(sensor_gyro_fifo_s &sample)
{
	if (sample.device_id != kGyroDeviceId) {
		return;
	}

	// 每包读取一次完整快照：逐点循环期间不混用不同版本的频率、相位和许可。
	update_state();
	const uint64_t now = hrt_absolute_time();

	if (!_state.enabled || _state.device_id != sample.device_id
	    || now - _state.timestamp > kStateTimeoutUs) {
		reset();
		_last_fifo_timestamp = 0;
		return;
	}

	const uint64_t first_sample = sample.timestamp_sample
				     - static_cast<uint64_t>(lroundf((sample.samples - 1) * sample.dt));

	if (_last_fifo_timestamp != 0
	    && (first_sample <= _last_fifo_timestamp
		|| first_sample - _last_fifo_timestamp > kGapDtFactor * sample.dt)) {
		reset();
	}

	// 即使任务仍发送心跳，没有新采样观测也不能无限外推旧相位。
	if (_state.phase_initialized
	    && (sample.timestamp_sample < _state.timestamp_sample
		|| sample.timestamp_sample - _state.timestamp_sample > kObservationTimeoutUs)) {
		reset();
	}

	int16_t *axes[] {sample.x, sample.y, sample.z};
	const bool apply = _state.compensation_allowed && _state.apply_enabled;

	gpr_gyro_raw_s raw{};
	raw.timestamp_sample = sample.timestamp_sample;
	raw.session_id = _session_id;
	raw.device_id = sample.device_id;
	raw.dt = sample.dt;
	raw.scale = sample.scale;
	raw.samples = sample.samples;
	raw.prediction_valid = true;
	const bool model_matches = model_matches_sample_period(sample.dt);

	if (!model_matches && _phase_valid) {
		reset();
	}

	for (unsigned i = 0; i < sample.samples; ++i) {
		const uint64_t time = sample.timestamp_sample
				     - static_cast<uint64_t>(lroundf((sample.samples - 1 - i) * sample.dt));
		raw.raw_samples[i] = axes[kReferenceAxis][i];
		const bool prediction_valid = model_matches && advance_phase(time);
		raw.prediction_valid = raw.prediction_valid && prediction_valid;

		if (prediction_valid && apply) {
			const auto prediction = offline_gpr::predict(_phase_rad);
			const float values[] {prediction.x, prediction.y, prediction.z};

			// 参考轴可仅用于跟踪，此时 predict 返回的对应分量为零。
			raw.predicted[i] = kCompensate[kReferenceAxis] ? values[kReferenceAxis] :
					   offline_gpr::predict_oscillation(_phase_rad);

			for (unsigned axis = 0; axis < 3; ++axis) {
				if (kCompensate[axis]) {
					const float counts = static_cast<float>(axes[axis][i]) - values[axis] / sample.scale;
					axes[axis][i] = math::constrainFloatToInt16(roundf(counts));
				}
			}

		} else if (prediction_valid) {
			raw.predicted[i] = offline_gpr::predict_oscillation(_phase_rad);
		}
	}

	raw.phase_epoch = _state.phase_epoch;
	raw.timestamp = hrt_absolute_time();
	_last_fifo_timestamp = sample.timestamp_sample;

	// 此通道发布的是扣除前计数及真实历史预测；公共 FIFO 由调用者在返回后发布。
	if (!_raw_pub.publish(raw)) {
		PX4_ERR("GPR raw publication failed");
		reset();
	}
}
