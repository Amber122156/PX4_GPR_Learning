#include "PhaseTracker.hpp"

#include <lib/mathlib/math/Limits.hpp>
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

using namespace gpr_config;

struct PhaseTracker::Buffers {
	uint64_t time[kHistoryCapacity];
	float measured[kHistoryCapacity];
	float predicted[kHistoryCapacity];
	// FFT 结束后复用为相关窗口工作区，不另外保存一份预测历史。
	float real[kFftSize];
	float imag[kFftSize];
};

PhaseTracker::~PhaseTracker()
{
	delete _buffers;
}

bool PhaseTracker::init()
{
	_buffers = new Buffers;
	return _buffers != nullptr;
}

void PhaseTracker::reset()
{
	_state = {};
	_head = 0;
	_count = 0;
	_segment_start = 0;
	_last_sample = 0;
	_last_frequency_update = 0;
	_last_correlation_update = 0;
	_prediction_begin = 0;
	_quality_good_since = 0;
	_quality_bad_since = 0;
	_nominal_dt_us = 0.f;
	_frequency_initialized = false;
	_spectrum_ok = false;
	_correlation_ready = false;
}

bool PhaseTracker::update(const gpr_gyro_raw_s &raw)
{
	// 仅首次输入/采样率改变时检查真实资源约束，禁止悄悄缩短时间窗。
	if (fabsf(raw.dt - _nominal_dt_us) > FLT_EPSILON) {
		const float required = ceilf(offline_gpr::kSpectrumWindowS * 1.e6f / raw.dt) + 1.f;

		if (required > static_cast<float>(kFftSize)
		    || offline_gpr::kFrequencySearchMaxHz >= 0.5e6f / raw.dt) {
			reset();
			return false;
		}
	}

	// 已收到有效预测后又丢失预测，说明驱动已因中断/过期作废相位。
	// 尚未收到首包预测时，也处理驱动对当前相位代号的明确拒绝；旧队列包不算拒绝。
	if ((_prediction_begin != 0 && (!raw.prediction_valid || raw.phase_epoch != _state.phase_epoch))
	    || (_state.phase_initialized && raw.phase_epoch == _state.phase_epoch && !raw.prediction_valid)) {
		reset();
	}

	_nominal_dt_us = raw.dt;
	const uint64_t window_us = static_cast<uint64_t>(lroundf(offline_gpr::kSpectrumWindowS * 1.e6f));
	const uint64_t spectrum_step_us = static_cast<uint64_t>(lroundf(offline_gpr::kSpectrumUpdateS * 1.e6f));
	const uint64_t correlation_step_us = static_cast<uint64_t>(lroundf(offline_gpr::kCorrelationUpdateS * 1.e6f));

	for (unsigned i = 0; i < raw.samples; ++i) {
		const uint64_t time = raw.timestamp_sample - static_cast<uint64_t>(lroundf((raw.samples - 1 - i) * raw.dt));

		if (_last_sample != 0 && (time <= _last_sample || time - _last_sample > kGapDtFactor * raw.dt)) {
			reset();
			_nominal_dt_us = raw.dt;
		}

		if (_count == 0) {
			_segment_start = time;
		}

		_buffers->time[_head] = time;
		_buffers->measured[_head] = raw.raw_samples[i] * raw.scale;
		_buffers->predicted[_head] = raw.predicted[i];
		_head = (_head + 1) % kHistoryCapacity;
		_count = math::min(_count + 1, kHistoryCapacity);
		_last_sample = time;
		_state.timestamp_sample = time;

		const size_t oldest = (_head + kHistoryCapacity - _count) % kHistoryCapacity;
		const uint64_t span = time - _buffers->time[oldest];

		if (_count == kHistoryCapacity && span < window_us) {
			reset();
			return false;
		}

		if (span >= window_us
		    && (_last_frequency_update == 0 || time - _last_frequency_update >= spectrum_step_us)) {
			update_frequency();

			if (!_state.phase_initialized && _spectrum_ok) {
				initialize_phase();
			}
		}

		if (_state.phase_initialized && raw.prediction_valid && raw.phase_epoch == _state.phase_epoch) {
			if (_prediction_begin == 0) {
				_prediction_begin = time;
			}

			const uint64_t cycle_us = static_cast<uint64_t>(lroundf(offline_gpr::kCorrelationCycles * 1.e6f
							/ _state.frequency_hz));

			if (time - _prediction_begin >= cycle_us
			    && (_last_correlation_update == 0 || time - _last_correlation_update >= correlation_step_us)) {
				_correlation_ready = update_correlation();
				_last_correlation_update = time;
			}
		}

		update_lock_state();
	}

	return true;
}

void PhaseTracker::update_frequency()
{
	const uint64_t window_us = static_cast<uint64_t>(lroundf(offline_gpr::kSpectrumWindowS * 1.e6f));
	const uint64_t cutoff = _last_sample - window_us;
	size_t first = (_head + kHistoryCapacity - _count) % kHistoryCapacity;
	size_t count = _count;

	while (_buffers->time[first] < cutoff) {
		first = (first + 1) % kHistoryCapacity;
		--count;
	}

	const float dt = static_cast<float>(_last_sample - _buffers->time[first]) * 1.e-6f / (count - 1);
	float mean = 0.f;

	for (size_t i = 0; i < count; ++i) {
		mean += _buffers->measured[(first + i) % kHistoryCapacity];
	}

	mean /= count;

	for (size_t i = 0; i < count; ++i) {
		const float hann = 0.5f * (1.f - cosf(kTwoPi * i / (count - 1)));
		_buffers->real[i] = (_buffers->measured[(first + i) % kHistoryCapacity] - mean) * hann;
	}

	memset(_buffers->real + count, 0, (kFftSize - count) * sizeof(float));
	memset(_buffers->imag, 0, sizeof(_buffers->imag));

	// 有界 radix-2 FFT：保留实测窗口，仅补到固定容量；不照搬离线 0.02 Hz 超长网格。
	for (size_t i = 1, j = 0; i < kFftSize; ++i) {
		size_t bit = kFftSize >> 1;

		for (; j & bit; bit >>= 1) {
			j ^= bit;
		}

		j ^= bit;

		if (i < j) {
			const float tmp = _buffers->real[i];
			_buffers->real[i] = _buffers->real[j];
			_buffers->real[j] = tmp;
		}
	}

	for (size_t length = 2; length <= kFftSize; length <<= 1) {
		const float angle = -kTwoPi / length;
		const float step_real = cosf(angle);
		const float step_imag = sinf(angle);

		for (size_t begin = 0; begin < kFftSize; begin += length) {
			float wr = 1.f;
			float wi = 0.f;

			for (size_t j = 0; j < length / 2; ++j) {
				const size_t a = begin + j;
				const size_t b = a + length / 2;
				const float br = wr * _buffers->real[b] - wi * _buffers->imag[b];
				const float bi = wr * _buffers->imag[b] + wi * _buffers->real[b];
				_buffers->real[b] = _buffers->real[a] - br;
				_buffers->imag[b] = _buffers->imag[a] - bi;
				_buffers->real[a] += br;
				_buffers->imag[a] += bi;
				const float next_wr = wr * step_real - wi * step_imag;
				wi = wr * step_imag + wi * step_real;
				wr = next_wr;
			}
		}
	}

	const float bin_hz = 1.f / (kFftSize * dt);
	const size_t low = static_cast<size_t>(ceilf(offline_gpr::kFrequencySearchMinHz / bin_hz));
	const size_t high = static_cast<size_t>(floorf(offline_gpr::kFrequencySearchMaxHz / bin_hz));
	size_t peak = low;

	for (size_t i = low; i <= high; ++i) {
		_buffers->real[i] = _buffers->real[i] * _buffers->real[i] + _buffers->imag[i] * _buffers->imag[i];
		_buffers->imag[i - low] = _buffers->real[i];

		if (_buffers->real[i] > _buffers->real[peak]) {
			peak = i;
		}
	}

	const size_t bins = high - low + 1;
	// 搜索频带只有少量频点。原位排序求中位数，沿用 PX4 的 C 排序接口。
	qsort(_buffers->imag, bins, sizeof(float), [](const void *lhs, const void *rhs) {
		const float a = *static_cast<const float *>(lhs);
		const float b = *static_cast<const float *>(rhs);
		return (a > b) - (a < b);
	});
	const float median = (_buffers->imag[(bins - 1) / 2] + _buffers->imag[bins / 2]) * 0.5f;
	const float peak_power = _buffers->real[peak];
	const float coverage = math::min(1.f, _nominal_dt_us * (count - 1)
					/ static_cast<float>(_last_sample - _buffers->time[first]));
	const float elapsed_s = static_cast<float>(_last_sample - _last_frequency_update) * 1.e-6f;
	_last_frequency_update = _last_sample;
	_spectrum_ok = false;

	if (peak == low || peak == high || peak_power <= FLT_MIN
	    || peak_power < offline_gpr::kFrequencyMinPeakRatio * median
	    || coverage < offline_gpr::kFrequencyMinRawCoverage) {
		return;
	}

	// 三点对数功率抛物线细化峰位；与离线补零网格的实现差异已明确确认。
	const float left = logf(math::max(_buffers->real[peak - 1], FLT_MIN));
	const float center = logf(peak_power);
	const float right = logf(math::max(_buffers->real[peak + 1], FLT_MIN));
	const float curvature = left - 2.f * center + right;

	if (curvature >= 0.f) {
		return;
	}

	const float offset = math::max(-0.5f, math::min(0.5f, 0.5f * (left - right) / curvature));
	const float frequency = (peak + offset) * bin_hz;

	if (frequency < offline_gpr::kRuntimeFrequencyMinHz || frequency > offline_gpr::kRuntimeFrequencyMaxHz) {
		return;
	}

	if (_frequency_initialized) {
		const float alpha = 1.f - expf(-elapsed_s / offline_gpr::kFrequencyFilterTauS);
		_state.frequency_hz += alpha * (frequency - _state.frequency_hz);

	} else {
		_state.frequency_hz = frequency;
		_frequency_initialized = true;
	}

	_spectrum_ok = _state.frequency_hz >= offline_gpr::kRuntimeFrequencyMinHz
		       && _state.frequency_hz <= offline_gpr::kRuntimeFrequencyMaxHz;
}

void PhaseTracker::initialize_phase()
{
	if (!update_correlation(true) || _state.correlation < offline_gpr::kPhaseMinCorrelation) {
		return;
	}

	// update_correlation(true) 已用同一个采样时间轴构造并匹配临时初始相位。
	_state.phase_anchor_rad = fmodf(_state.phase_anchor_rad + _state.phase_error_rad + kTwoPi, kTwoPi);
	_state.phase_anchor_timestamp = _last_sample;
	_state.phase_epoch = ++_epoch_counter;
	_state.phase_initialized = true;
	_state.phase_error_rad = 0.f;
	_state.correction_id = 0;
	_state.correction_timestamp = 0;
	_prediction_begin = 0;
	_correlation_ready = false;
	_last_correlation_update = 0;
}

bool PhaseTracker::update_correlation(bool initializing)
{
	const uint64_t window_us = static_cast<uint64_t>(lroundf(offline_gpr::kCorrelationCycles * 1.e6f
						/ _state.frequency_hz));
	const uint64_t cutoff = _last_sample - window_us;
	size_t first = (_head + kHistoryCapacity - _count) % kHistoryCapacity;
	size_t count = _count;

	while (_buffers->time[first] < cutoff) {
		first = (first + 1) % kHistoryCapacity;
		--count;
	}

	const uint64_t time0 = _buffers->time[first];
	// 与冻结模型离线回放相同，启动用的临时相位从本段首个采样时刻起算。
	// 只在建立锚点时计算整段偏移；逐点匹配仍使用这一小窗口内的相对时间。
	float phase0 = 0.f;

	if (initializing) {
		const double cycles = static_cast<double>(_state.frequency_hz) * static_cast<double>(time0 - _segment_start) * 1.e-6;
		phase0 = static_cast<float>(cycles - floor(cycles)) * kTwoPi;
	}

	float measured_mean = 0.f;
	float predicted_mean = 0.f;

	for (size_t i = 0; i < count; ++i) {
		const size_t index = (first + i) % kHistoryCapacity;
		_buffers->real[i] = _buffers->measured[index];

		if (initializing) {
			const float phase = phase0 + kTwoPi * _state.frequency_hz
					    * static_cast<float>(_buffers->time[index] - time0) * 1.e-6f;
			_buffers->imag[i] = offline_gpr::predict_oscillation(phase);

		} else {
			// 必须使用驱动当时生成的值，不按最新频率/校正重算旧预测。
			_buffers->imag[i] = _buffers->predicted[index];
		}

		measured_mean += _buffers->real[i];
		predicted_mean += _buffers->imag[i];
	}

	measured_mean /= count;
	predicted_mean /= count;

	for (size_t i = 0; i < count; ++i) {
		_buffers->real[i] -= measured_mean;
		_buffers->imag[i] -= predicted_mean;
	}

	// 对齐 np.correlate(predicted, measured, "full") 的位移符号与选峰规则。
	const int n = static_cast<int>(count);
	float best_sum = -FLT_MAX;
	int best_lag = 0;

	for (int lag = -(n - 1); lag < n; ++lag) {
		const int measured_start = math::max(0, -lag);
		const int measured_end = math::min(n, n - lag);
		float sum = 0.f;

		for (int j = measured_start; j < measured_end; ++j) {
			sum += _buffers->real[j] * _buffers->imag[j + lag];
		}

		if (sum > best_sum) {
			best_sum = sum;
			best_lag = lag;
		}
	}

	float measured_energy = 0.f;
	float predicted_energy = 0.f;

	for (int j = math::max(0, -best_lag); j < math::min(n, n - best_lag); ++j) {
		measured_energy += _buffers->real[j] * _buffers->real[j];
		predicted_energy += _buffers->imag[j + best_lag] * _buffers->imag[j + best_lag];
	}

	const float norm = sqrtf(measured_energy * predicted_energy);

	// 实测窗口可暂时失去周期运动；零能量不能被当成可靠相关。
	if (norm <= FLT_MIN) {
		_state.correlation = 0.f;
		return false;
	}

	_state.correlation = math::max(-1.f, math::min(1.f, best_sum / norm));
	const float dt = static_cast<float>(_last_sample - time0) * 1.e-6f / (count - 1);
	const float error = kTwoPi * _state.frequency_hz * dt * best_lag;
	_state.phase_error_rad = atan2f(sinf(error), cosf(error));

	if (initializing) {
		_state.phase_anchor_rad = fmodf(phase0 + kTwoPi * _state.frequency_hz
						 * static_cast<float>(_last_sample - time0) * 1.e-6f, kTwoPi);

	} else {
		_state.correction_timestamp = _last_sample;
		++_state.correction_id;
	}

	return true;
}

void PhaseTracker::update_lock_state()
{
	const bool enter_quality = _state.phase_initialized && _spectrum_ok && _correlation_ready
				   && _state.correlation >= offline_gpr::kPhaseMinCorrelation
				   && fabsf(_state.phase_error_rad) <= offline_gpr::kPhaseMaxAlignmentErrorRad;
	const bool hold_quality = _state.phase_initialized && _spectrum_ok && _correlation_ready
				  && _state.correlation >= kHoldCorrelation
				  && fabsf(_state.phase_error_rad) <= kHoldPhaseErrorRad;

	if (!_state.locked) {
		_quality_bad_since = 0;

		if (enter_quality) {
			if (_quality_good_since == 0) {
				_quality_good_since = _last_sample;
			}

			if (static_cast<float>(_last_sample - _quality_good_since) * 1.e-6f
			    >= offline_gpr::kPhaseSettleCycles / _state.frequency_hz) {
				_state.locked = true;
			}

		} else {
			_quality_good_since = 0;
		}

	} else if (hold_quality) {
		_quality_bad_since = 0;

	} else {
		_quality_good_since = 0;

		if (_quality_bad_since == 0) {
			_quality_bad_since = _last_sample;
		}

		if (static_cast<float>(_last_sample - _quality_bad_since) * 1.e-6f >= kUnlockDelayS) {
			_state.locked = false;
		}
	}

	// 退出延时只用于状态滞回，当前观测失效时立即停止扣除。
	_state.compensation_allowed = _state.locked && hold_quality;
}
