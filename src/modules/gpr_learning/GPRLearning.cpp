#include "GPRLearning.hpp"

#include <inttypes.h>
GPRLearning::GPRLearning() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

bool GPRLearning::init()
{
	if (!_tracker.init()) {
		PX4_ERR("GPR tracking workspace allocation failed");
		return false;
	}

	update_parameters();

	// 初始状态先发布，驱动才能在启用后开始投递原始数据，避免互相等待。
	if (!publish_state()) {
		return false;
	}

	ScheduleOnInterval(gpr_config::kRunIntervalUs);
	return true;
}

void GPRLearning::Run()
{
	if (should_exit()) {
		_enabled = false;
		publish_state();
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const bool previously_enabled = _enabled;
	parameter_update_s update;

	if (_parameter_update_sub.update(&update)) {
		update_parameters();
	}

	gpr_gyro_raw_s raw;
	bool state_changed = previously_enabled != _enabled;

	// 最多消费一份队列容量，避免持续到达的数据把一次 Run 无限延长。
	for (unsigned i = 0; i < gpr_gyro_raw_s::ORB_QUEUE_LENGTH && _raw_sub.update(&raw); ++i) {
		if (!_enabled || raw.session_id != _session_id || raw.device_id != gpr_config::kGyroDeviceId) {
			continue;
		}

		if (!gpr_config::model_matches_sample_period(raw.dt)) {
			if (_tracker.state().timestamp_sample != 0) {
				_tracker.reset();
				state_changed = true;
			}

			continue;
		}

		if (!_tracker.update(raw)) {
			PX4_ERR("GPR sampling rate incompatible with FFT capacity, model window or search band");
			_enabled = false;
			publish_state();
			ScheduleClear();
			exit_and_cleanup();
			return;
		}

		state_changed = true;
	}

	_rc_sub.update();
	const uint64_t now = hrt_absolute_time();
	const uint8_t apply_mode = _rc_apply_switch.update(_rc_sub.get(), now, _enabled);
	state_changed |= (apply_mode != _apply_mode);
	_apply_mode = apply_mode;

	const uint64_t last_observation = _tracker.state().timestamp_sample;

	if (last_observation != 0 && now - last_observation > gpr_config::kObservationTimeoutUs) {
		// 原始数据停更时也要退锁；观测时间不能靠定时心跳续期。
		_tracker.reset();
		state_changed = true;
	}

	if ((state_changed || now - _last_publish >= gpr_config::kHeartbeatIntervalUs) && !publish_state()) {
		// 发布失败已明确报错；停止模块后驱动按心跳超时旁路，不停止 IMU 发布。
		_enabled = false;
		ScheduleClear();
		exit_and_cleanup();
	}
}

void GPRLearning::update_parameters()
{
	updateParams();
	const bool requested = _param_gpr_enable.get() != 0;

	if (requested != _enabled) {
		_enabled = requested;
		_tracker.reset();

		if (_enabled) {
			_session_id = hrt_absolute_time();
		}
	}
}

bool GPRLearning::publish_state()
{
	gpr_phase_state_s state = _tracker.state();
	state.timestamp = hrt_absolute_time();
	state.device_id = gpr_config::kGyroDeviceId;
	state.session_id = _session_id;
	state.enabled = _enabled;
	state.apply_mode = _enabled ? _apply_mode : gpr_phase_state_s::MODE_OFF;
	state.apply_enabled = state.apply_mode != gpr_phase_state_s::MODE_OFF;
	state.compensation_allowed = state.compensation_allowed && _enabled;

	if (!_enabled) {
		state.phase_initialized = false;
		state.locked = false;
	}

	if (!_state_pub.publish(state)) {
		PX4_ERR("GPR phase-state publication failed");
		return false;
	}

	_last_publish = state.timestamp;
	return true;
}

int GPRLearning::print_status()
{
	uORB::Subscription state_sub{ORB_ID(gpr_phase_state)};
	gpr_phase_state_s state;

	if (!state_sub.copy(&state)) {
		PX4_ERR("GPR phase state unavailable");
		return PX4_ERROR;
	}

	PX4_INFO("reference: %s, gyro: %" PRIu32 ", expected dt: %.1f us",
		 offline_gpr::kPhaseReferenceChannel, state.device_id, (double)gpr_config::kSamplePeriodUs);
	PX4_INFO("model axes roll: %d, pitch: %d, yaw: %d",
		 (int)offline_gpr::kEnableRoll, (int)offline_gpr::kEnablePitch, (int)offline_gpr::kEnableYaw);
	PX4_INFO("enabled: %d, initialized: %d, locked: %d, compensation: %d",
		 (int)state.enabled, (int)state.phase_initialized, (int)state.locked, (int)state.compensation_allowed);
	const char *mode = state.apply_mode == gpr_phase_state_s::MODE_ROLL_PITCH ? "ROLL+PITCH" :
			   state.apply_mode == gpr_phase_state_s::MODE_PITCH ? "PITCH" : "OFF";
	PX4_INFO("CH10 mode: %u (%s), tracking permits: %d", (unsigned)state.apply_mode, mode,
		 (int)state.compensation_allowed);
	PX4_INFO("frequency: %.4f Hz, correlation: %.3f, phase error: %.4f rad",
		 (double)state.frequency_hz, (double)state.correlation, (double)state.phase_error_rad);
	return PX4_OK;
}

int GPRLearning::task_spawn(int argc, char *argv[])
{
	GPRLearning *instance = new GPRLearning();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("GPR module allocation failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int GPRLearning::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int GPRLearning::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Track the model-selected gyro channel frequency and phase for a frozen periodic model.
GPR_ENABLE enables tracking. RC channel 10 controls subtraction when tracking permits it.
Low selects observation, middle requests pitch, high requests roll and pitch.
Select low first after enabling or RC loss. Valid phase lock is required for subtraction.
The module does not train a GPR model in flight.
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("gpr_learning", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

// 转入 PX4 模块命令分发；输入：命令行参数；输出：start/stop/status 的执行返回码。
extern "C" __EXPORT int gpr_learning_main(int argc, char *argv[])
{
	return GPRLearning::main(argc, argv);
}
