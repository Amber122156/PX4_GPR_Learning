#pragma once

#include "PhaseTracker.hpp"
#include "RcApplySwitch.hpp"

#include <drivers/drv_hrt.h>
#include <lib/gpr_compensation/GprConfig.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/gpr_gyro_raw.h>
#include <uORB/topics/gpr_phase_state.h>
#include <uORB/topics/parameter_update.h>

class GPRLearning : public ModuleBase<GPRLearning>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	// 创建模块及其消息端点；输入：无；输出：尚未调度的模块对象。
	GPRLearning();
	~GPRLearning() override = default;

	// 分配跟踪工作区并开始周期调度；输入：无；输出：启动是否成功。
	bool init();

	// PX4 命令入口创建并初始化对象；输入：命令参数；输出：PX4 返回码。
	static int task_spawn(int argc, char *argv[]);
	// 拒绝未定义命令；输入：命令参数；输出：用法提示返回码。
	static int custom_command(int argc, char *argv[]);
	// 显示命令用法；输入：可选错误原因；输出：PX4 返回码。
	static int print_usage(const char *reason = nullptr);
	// 从公共状态快照读取状态，避免访问工作队列中的可变对象；输入：无；输出：PX4 返回码。
	int print_status() override;

private:
	// 执行退出、参数更新、队列消费和状态发布；输入：调度事件；输出：最新跟踪状态消息。
	void Run() override;
	// 应用 GPR_ENABLE，启用时建立新会话并清除旧跟踪；输入：当前参数；输出：更新内部请求状态。
	void update_parameters();
	// 添加会话与发布时间，保留各采样时间语义；输入：跟踪结果；输出：消息发布是否成功。
	bool publish_state();

	PhaseTracker _tracker;
	RcApplySwitch _rc_apply_switch;
	uORB::SubscriptionData<rc_channels_s> _rc_sub{ORB_ID(rc_channels)};
	uORB::Subscription _raw_sub{ORB_ID(gpr_gyro_raw)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Publication<gpr_phase_state_s> _state_pub{ORB_ID(gpr_phase_state)};
	uint64_t _session_id{0};
	uint64_t _last_publish{0};
	bool _enabled{false};
	uint8_t _apply_mode{gpr_phase_state_s::MODE_OFF};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::GPR_ENABLE>) _param_gpr_enable
	)
};
