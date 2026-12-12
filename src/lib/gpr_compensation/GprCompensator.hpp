#pragma once

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/gpr_gyro_raw.h>
#include <uORB/topics/gpr_phase_state.h>
#include <uORB/topics/sensor_gyro_fifo.h>

class GprCompensator
{
public:
	// 输入：已旋转到板坐标系、含完整时间和比例信息的 FIFO；输出：原位修改模型所选通道上允许补偿的采样点。
	void process_fifo(sensor_gyro_fifo_s &sample);

private:
	// 输入：最新 uORB 状态；输出：更新本地快照，会话切换时清除旧相位。
	void update_state();
	// 输入：当前真实采样时刻 us；输出：是否得到该时刻的相位，结果存入 _phase_rad。
	bool advance_phase(uint64_t timestamp_sample);
	// 输入：当前快照；输出：清除本地相位并拒绝重复使用已经失效的初始化代号。
	void reset();

	uORB::Subscription _state_sub{ORB_ID(gpr_phase_state)};
	uORB::Publication<gpr_gyro_raw_s> _raw_pub{ORB_ID(gpr_gyro_raw)};
	gpr_phase_state_s _state{};
	uint64_t _session_id{0};
	uint64_t _last_fifo_timestamp{0};
	uint64_t _last_sample_timestamp{0};
	uint32_t _phase_epoch{0};
	uint32_t _blocked_epoch{0};
	uint32_t _correction_id{0};
	float _phase_rad{0.f};
	bool _phase_valid{false};
};
