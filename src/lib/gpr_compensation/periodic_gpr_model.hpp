// Legacy BMI088 fit from a 500 us baseline. The current 1000 us FIFO will bypass it.
#pragma once
#include <math.h>
#include <cstdint>

namespace offline_gpr {
static constexpr std::uint32_t kSchemaVersion = 3;
static constexpr std::uint32_t kDeviceId = 6684690;
static constexpr float kTrainingSamplePeriodUs = 500.f;
static constexpr char kModelId[] = "bbd2a6d5ee3bd7d6";
static constexpr std::uint16_t kHarmonics = 3;
static constexpr float kSinCoefficients[kHarmonics] = {7.913373709e-01f, -2.555857413e-02f, 2.547065914e-02f};
static constexpr float kCosCoefficients[kHarmonics] = {3.386559784e-01f, -7.885204256e-02f, 2.125116810e-02f};
static constexpr float kTrainingFrequencyHz = 1.066121387e+01f;
static constexpr float kRuntimeFrequencyMinHz = 1.010597610e+01f;
static constexpr float kRuntimeFrequencyMaxHz = 1.121016312e+01f;
static constexpr float kSpectrumWindowS = 1.279999971e+00f;
static constexpr float kSpectrumUpdateS = 1.599999964e-01f;
static constexpr float kFrequencyStepHz = 1.999999955e-02f;
static constexpr float kFrequencySearchMinHz = 8.000000000e+00f;
static constexpr float kFrequencySearchMaxHz = 1.900000000e+01f;
static constexpr float kFrequencyFilterTauS = 5.000000000e-01f;
static constexpr float kCorrelationCycles = 1.000000000e+00f;
static constexpr float kPhaseCorrectionGain = 1.500000060e-01f;
static constexpr float kPhaseCorrectionMaxRad = 7.999999821e-02f;
static constexpr float kPhaseStepCorrectionFraction = 4.000000060e-01f;
static constexpr float kPhaseMinCorrelation = 7.500000000e-01f;
static constexpr float kPhaseMaxAlignmentErrorRad = 5.500000119e-01f;
static constexpr float kPhaseSettleCycles = 1.000000000e+00f;
static constexpr float kCorrelationUpdateS = 2.500000037e-02f;
static constexpr float kFrequencyMinRawCoverage = 8.500000238e-01f;
static constexpr float kFrequencyMinPeakRatio = 4.000000000e+00f;

// 输入：共同相位 [0,2π)；输出：互相关参考或应从 wy 扣除的周期分量 rad/s，不含周期均值。
inline float predict_oscillation(float phase)
{
    // Clenshaw 递推与有限傅里叶和等价；每个样本只计算一次 sin 和 cos。
    const float s = sinf(phase);
    const float c = cosf(phase);
    float u1 = 0.0f, u2 = 0.0f, v1 = 0.0f, v2 = 0.0f;
    for (std::uint16_t h = kHarmonics; h > 0; --h) {
        const float u = kCosCoefficients[h - 1] + 2.0f * c * u1 - u2;
        const float v = kSinCoefficients[h - 1] + 2.0f * c * v1 - v2;
        u2 = u1;
        u1 = u;
        v2 = v1;
        v1 = v;
    }
    return s * v1 + c * u1 - u2;
}
} // namespace offline_gpr
