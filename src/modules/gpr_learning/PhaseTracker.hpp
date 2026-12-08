#pragma once

#include <lib/gpr_compensation/GprConfig.hpp>
#include <uORB/topics/gpr_gyro_raw.h>
#include <uORB/topics/gpr_phase_state.h>

class PhaseTracker
{
public:
	PhaseTracker() = default;
	// 输入：无；作用：释放 init() 一次性分配的历史和计算工作区；输出：无。
	~PhaseTracker();

	// 输入：无；作用：一次性分配有界工作区；输出：分配是否成功。
	bool init();
	// 输入：无；作用：清除窗口、频率和锁定状态，保留工作区及相位代号计数；输出：无。
	void reset();
	// 输入：本次会话的原始 FIFO/实际预测；输出：窗口容量是否足够，跟踪结果存入 state()。
	bool update(const gpr_gyro_raw_s &raw);
	// 输入：无；输出：最近跟踪状态的只读引用；发布时间、会话和 enabled 由模块填写。
	const gpr_phase_state_s &state() const { return _state; }

private:
	// 输入：内部最近一个完整时间窗；作用：FFT、主峰插值、频率低通；输出：更新频率及频谱有效性。
	void update_frequency();
	// 输入：有效频率和原始历史；作用：匹配冻结模型零点；输出：初始相位及其采样时间。
	void initialize_phase();
	// 输入：是否为启动匹配；正常运行只读历史预测，启动时临时构造模型波形；输出：相关是否可计算。
	bool update_correlation(bool initializing = false);
	// 输入：已有频谱/相关结果和最新采样时间；作用：进入确认及退出滞回；输出：锁定与补偿许可。
	void update_lock_state();

	struct Buffers;
	Buffers *_buffers{nullptr};
	gpr_phase_state_s _state{};
	size_t _head{0};
	size_t _count{0};
	uint32_t _epoch_counter{0};
	uint64_t _segment_start{0};
	uint64_t _last_sample{0};
	uint64_t _last_frequency_update{0};
	uint64_t _last_correlation_update{0};
	uint64_t _prediction_begin{0};
	uint64_t _quality_good_since{0};
	uint64_t _quality_bad_since{0};
	float _nominal_dt_us{0.f};
	bool _frequency_initialized{false};
	bool _spectrum_ok{false};
	bool _correlation_ready{false};
};
