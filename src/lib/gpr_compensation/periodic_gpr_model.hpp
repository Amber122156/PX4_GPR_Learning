// 自动生成：更换本文件后须重新编译并刷写 PX4 固件。
#pragma once
#include <math.h>
#include <cstdint>

namespace offline_gpr {
static constexpr std::uint32_t kSchemaVersion = 3;
static constexpr char kPhaseReferenceChannel[] = "wy";
static constexpr unsigned kPhaseReferenceAxis = 1;
static constexpr float kTrainingFrequencyHz = 1.542999458e+01f;
static constexpr float kRuntimeFrequencyMinHz = 1.485536671e+01f;
static constexpr float kRuntimeFrequencyMaxHz = 1.601148987e+01f;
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
namespace wy {
static constexpr char kModelId[] = "bfdd3f2057d9b985";
static constexpr std::uint16_t kHarmonics = 3;
static constexpr float kSinCoefficients[kHarmonics] = {-4.975545704e-01f, -1.426072866e-01f, 2.771408856e-01f};
static constexpr float kCosCoefficients[kHarmonics] = {1.009135485e+00f, 1.896232963e-01f, -1.496443301e-01f};

// 输入：相位 [0,2π)；输出：wy的周期分量 rad/s，不含周期均值。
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
} // namespace wy

namespace wx {
static constexpr char kModelId[] = "6363af1fbfbb4f15";
static constexpr std::uint16_t kHarmonics = 3;
static constexpr float kSinCoefficients[kHarmonics] = {3.343831003e-02f, -2.343225181e-01f, -6.963112205e-02f};
static constexpr float kCosCoefficients[kHarmonics] = {-1.668394804e-01f, -3.656595647e-01f, -6.039655954e-02f};

// 输入：相位 [0,2π)；输出：wx的周期分量 rad/s，不含周期均值。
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
} // namespace wx

using wy::predict_oscillation;
static constexpr bool kEnableRoll = true;
static constexpr bool kEnablePitch = true;
static constexpr bool kEnableYaw = false;
struct Compensation { float x, y, z; };
inline Compensation predict(float phase)
{
    return {wx::predict_oscillation(phase), wy::predict_oscillation(phase), 0.0f};
}
} // namespace offline_gpr
