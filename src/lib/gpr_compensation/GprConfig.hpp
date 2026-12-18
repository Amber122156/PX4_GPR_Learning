#pragma once

#include "periodic_gpr_model.hpp"
#include <cstddef>
#include <cstdint>

namespace gpr_config
{
// 模型接口只在编译入口校验；内部直接使用 schema 3 的约定。
static_assert(offline_gpr::kSchemaVersion == 3, "GPR requires model schema 3");
static_assert(offline_gpr::kPhaseStepCorrectionFraction > 0.f
	      && offline_gpr::kPhaseStepCorrectionFraction < 1.f, "Phase must advance forward");

constexpr unsigned kReferenceAxis = offline_gpr::kPhaseReferenceAxis;
static_assert(kReferenceAxis < 3 && sizeof(offline_gpr::kPhaseReferenceChannel) == 3
	      && offline_gpr::kPhaseReferenceChannel[0] == 'w'
	      && offline_gpr::kPhaseReferenceChannel[1] == "xyz"[kReferenceAxis], "Invalid GPR reference axis");
constexpr bool kCompensate[] {offline_gpr::kEnableRoll, offline_gpr::kEnablePitch, offline_gpr::kEnableYaw};

constexpr float kTwoPi = 6.2831853071795864769f;
// 来自训练日志 sensor_gyro_fifo[0]，不按启动时不稳定的实例顺序选择 IMU。
constexpr uint32_t kGyroDeviceId = 6684690;
// 多轴头文件未导出设备号和采样周期，沿用本机 BMI088 的 1 kHz 配置。
constexpr float kSamplePeriodUs = 1000.f;

inline bool model_matches_sample_period(float dt)
{
	return fabsf(dt - kSamplePeriodUs) <= 1.f;
}

constexpr uint32_t kRunIntervalUs = 2000;
constexpr uint64_t kStateTimeoutUs = 100000;
constexpr uint64_t kHeartbeatIntervalUs = kStateTimeoutUs / 4;
constexpr uint64_t kObservationTimeoutUs = 50000;
// 在线不补造缺失的 FIFO 点；超过此相邻间隔即中断跟踪，重新积累窗口。
constexpr float kGapDtFactor = 1.5f;
constexpr size_t kFftSize = 4096;
constexpr size_t kHistoryCapacity = kFftSize;
constexpr float kUnlockDelayS = 0.10f;
// 进入和保持使用不同阈值，避免边界附近反复开关。失效期间立即旁路。
constexpr float kHoldCorrelation = offline_gpr::kPhaseMinCorrelation - 0.10f;
constexpr float kHoldPhaseErrorRad = offline_gpr::kPhaseMaxAlignmentErrorRad + 0.15f;

static_assert((kFftSize & (kFftSize - 1)) == 0, "FFT length must be a power of two");
} // namespace gpr_config
