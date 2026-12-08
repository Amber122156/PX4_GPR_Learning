/****************************************************************************
 *
 *   Copyright (c) 2020-2022 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include "ActuatorEffectivenessQuadFlappingWing.hpp"

#include <drivers/drv_hrt.h>
#include <mathlib/mathlib.h>
#include <uORB/Publication.hpp>

using namespace matrix;

class ActuatorEffectivenessQuadFlappingWingTest : public ::testing::Test, public ModuleParams
{
public:
	ActuatorEffectivenessQuadFlappingWingTest() : ModuleParams(nullptr), _effectiveness(this) {}

protected:
	void SetUp() override
	{
		param_control_autosave(false);
		const int32_t count = 5;
		const int32_t motor_5 = 105;
		const float share_max = 30.f;
		ASSERT_EQ(param_set(param_find("CA_ROTOR_COUNT"), &count), 0);
		ASSERT_EQ(param_set(param_find("PWM_MAIN_FUNC7"), &motor_5), 0);
		ASSERT_EQ(param_set(param_find("CA_FLAP_MAX"), &share_max), 0);

		constexpr float arm = .053033f;
		const float positions[4][2] {{arm, arm}, {-arm, -arm}, {arm, -arm}, {-arm, arm}};

		for (int i = 0; i < 5; ++i) {
			const bool wing = i == 4;
			const float x = wing ? 0.f : positions[i][0];
			const float y = wing ? 0.f : positions[i][1];
			const float z = wing ? -.05f : .04f;
			const float moment = wing ? 0.f : (i < 2 ? .05f : -.05f);
			const float ct = wing ? WingCt : RotorCt;
			const float axis = -1.f;
			const float zero = 0.f;
			char parameter[17];

			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_PX", i);
			ASSERT_EQ(param_set(param_find(parameter), &x), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_PY", i);
			ASSERT_EQ(param_set(param_find(parameter), &y), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_PZ", i);
			ASSERT_EQ(param_set(param_find(parameter), &z), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_KM", i);
			ASSERT_EQ(param_set(param_find(parameter), &moment), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_CT", i);
			ASSERT_EQ(param_set(param_find(parameter), &ct), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_AX", i);
			ASSERT_EQ(param_set(param_find(parameter), &zero), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_AY", i);
			ASSERT_EQ(param_set(param_find(parameter), &zero), 0);
			snprintf(parameter, sizeof(parameter), "CA_ROTOR%d_AZ", i);
			ASSERT_EQ(param_set(param_find(parameter), &axis), 0);
		}

		ASSERT_TRUE(updateConfiguration());
		ASSERT_EQ(_configuration.num_actuators_matrix[0], 5);
		_armed.armed = true;
		publishState();
		_rc.channel_count = 15;
		publishKnob(1.f);
		_baseline.control[0] = .65f;
		_baseline.control[1] = .50f;
		_baseline.control[2] = .45f;
		_baseline.control[3] = .55f;
	}

	bool updateConfiguration()
	{
		updateParams();
		_configuration = {};
		return _effectiveness.getEffectivenessMatrix(_configuration, EffectivenessUpdateReason::CONFIGURATION_UPDATE);
	}

	void publishState()
	{
		_armed.timestamp = _land.timestamp = _failure.timestamp = hrt_absolute_time();
		ASSERT_TRUE(_armed_pub.publish(_armed));
		ASSERT_TRUE(_land_pub.publish(_land));
		ASSERT_TRUE(_failure_pub.publish(_failure));
	}

	void publishKnob(float value)
	{
		_rc.timestamp = hrt_absolute_time();
		_rc.channels[14] = value;
		ASSERT_TRUE(_rc_pub.publish(_rc));
	}

	void expectQuadOnly(actuator_motors_s motors)
	{
		_effectiveness.redistributeLift(motors, -.5f);
		EXPECT_FALSE(PX4_ISFINITE(motors.control[4]));

		for (int i = 0; i < 4; ++i) {
			EXPECT_FLOAT_EQ(motors.control[i], _baseline.control[i]);
		}
	}

	void expectControlPreserved(const actuator_motors_s &original, const actuator_motors_s &motors, float wing_ct)
	{
		ActuatorEffectiveness::ActuatorVector before{};
		ActuatorEffectiveness::ActuatorVector after{};

		for (int i = 0; i < 4; ++i) {
			before(i) = original.control[i];
			after(i) = motors.control[i];
			EXPECT_GE(motors.control[i], 0.f);
		}

		const auto &matrix = _configuration.effectiveness_matrices[0];
		const Vector<float, ActuatorEffectiveness::NUM_AXES> demand = matrix * before;
		Vector<float, ActuatorEffectiveness::NUM_AXES> delivered = matrix * after;
		delivered(5) -= motors.control[4] * wing_ct;
		EXPECT_GE(motors.control[4], 0.f);
		EXPECT_LE(motors.control[4], 1.f);

		for (int i = 0; i < ActuatorEffectiveness::NUM_AXES; ++i) {
			EXPECT_NEAR(delivered(i), demand(i), 1e-5f);
		}
	}

	static constexpr float RotorCt = 6.5f;
	static constexpr float WingCt = 15.f;
	ActuatorEffectivenessQuadFlappingWing _effectiveness;
	ActuatorEffectiveness::Configuration _configuration{};
	actuator_motors_s _baseline{};
	actuator_armed_s _armed{};
	vehicle_land_detected_s _land{};
	failure_detector_status_s _failure{};
	rc_channels_s _rc{};
	uORB::Publication<actuator_armed_s> _armed_pub{ORB_ID(actuator_armed)};
	uORB::Publication<vehicle_land_detected_s> _land_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<failure_detector_status_s> _failure_pub{ORB_ID(failure_detector_status)};
	uORB::Publication<rc_channels_s> _rc_pub{ORB_ID(rc_channels)};
};

TEST_F(ActuatorEffectivenessQuadFlappingWingTest, Ch15CommandsLiftShareAndPreservesControl)
{
	for (int i = 0; i < ActuatorEffectiveness::NUM_AXES; ++i) {
		EXPECT_FLOAT_EQ(_configuration.effectiveness_matrices[0](i, 4), 0.f);
	}

	for (float knob : {0.f, 1.f, 2.f}) {
		publishKnob(knob);
		auto motors = _baseline;
		_effectiveness.redistributeLift(motors, -.5f);
		ASSERT_TRUE(PX4_ISFINITE(motors.control[4]));
		const float share = math::constrain((knob + 1.f) * .5f, 0.f, 1.f) * .3f;
		const float lift = RotorCt * (.65f + .50f + .45f + .55f);
		EXPECT_NEAR(motors.control[4] * WingCt, lift * share, 1e-5f);
		expectControlPreserved(_baseline, motors, WingCt);
	}

	for (float knob : {-2.f, -1.f}) {
		publishKnob(knob);
		expectQuadOnly(_baseline);
	}
}

TEST_F(ActuatorEffectivenessQuadFlappingWingTest, CapacityAndShareParametersUpdateIndependently)
{
	const float lift = RotorCt * (.65f + .50f + .45f + .55f);

	for (float wing_ct : {15.f, 18.f}) {
		ASSERT_EQ(param_set(param_find("CA_ROTOR4_CT"), &wing_ct), 0);

		for (float share_max : {30.f, 60.f}) {
			ASSERT_EQ(param_set(param_find("CA_FLAP_MAX"), &share_max), 0);
			ASSERT_TRUE(updateConfiguration());
			publishKnob(1.f);
			auto motors = _baseline;
			_effectiveness.redistributeLift(motors, -.5f);
			ASSERT_TRUE(PX4_ISFINITE(motors.control[4]));
			EXPECT_NEAR(motors.control[4] * wing_ct, lift * share_max * .01f, 1e-5f);
			expectControlPreserved(_baseline, motors, wing_ct);
		}
	}

	for (float share_max : {-10.f, 0.f, NAN}) {
		ASSERT_EQ(param_set(param_find("CA_FLAP_MAX"), &share_max), 0);
		ASSERT_TRUE(updateConfiguration());
		publishKnob(1.f);
		expectQuadOnly(_baseline);
	}
}

TEST_F(ActuatorEffectivenessQuadFlappingWingTest, LimitsTransferToRotorAndWingCapacity)
{
	auto limited = _baseline;
	limited.control[0] = .01f;
	publishKnob(1.f);
	auto motors = limited;
	_effectiveness.redistributeLift(motors, -.5f);
	EXPECT_NEAR(motors.control[0], 0.f, 1e-6f);
	EXPECT_NEAR(motors.control[4] * WingCt, .01f * 4.f * RotorCt, 1e-5f);
	expectControlPreserved(limited, motors, WingCt);

	const float wing_ct = 3.f;
	ASSERT_EQ(param_set(param_find("CA_ROTOR4_CT"), &wing_ct), 0);
	ASSERT_TRUE(updateConfiguration());
	publishKnob(1.f);
	motors = _baseline;
	_effectiveness.redistributeLift(motors, -.5f);
	EXPECT_FLOAT_EQ(motors.control[4], 1.f);
	expectControlPreserved(_baseline, motors, wing_ct);
}

TEST_F(ActuatorEffectivenessQuadFlappingWingTest, RejectsUnavailableRcAndUnsafeStates)
{
	_rc.signal_lost = true;
	publishKnob(1.f);
	expectQuadOnly(_baseline);
	_rc.signal_lost = false;
	_rc.timestamp = hrt_absolute_time() - 600_ms;
	ASSERT_TRUE(_rc_pub.publish(_rc));
	expectQuadOnly(_baseline);
	_rc.channel_count = 14;
	publishKnob(1.f);
	expectQuadOnly(_baseline);
	_rc.channel_count = 15;
	publishKnob(NAN);
	expectQuadOnly(_baseline);
	publishKnob(1.f);

	_land.landed = true;
	publishState();
	expectQuadOnly(_baseline);
	_land.landed = false;
	_armed.armed = false;
	publishState();
	expectQuadOnly(_baseline);
	_armed.armed = true;
	_armed.kill = true;
	publishState();
	expectQuadOnly(_baseline);
	_armed.kill = false;
	_failure.fd_motor = true;
	publishState();
	expectQuadOnly(_baseline);
	_failure.fd_motor = false;
	publishState();
	auto reversible = _baseline;
	reversible.reversible_flags = 1u << 4;
	expectQuadOnly(reversible);
}

TEST_F(ActuatorEffectivenessQuadFlappingWingTest, RejectsInvalidMappingAndWingGeometry)
{
	const int32_t disabled = 0;
	ASSERT_EQ(param_set(param_find("PWM_MAIN_FUNC7"), &disabled), 0);
	ASSERT_TRUE(updateConfiguration());
	expectQuadOnly(_baseline);
	const int32_t motor_5 = 105;
	ASSERT_EQ(param_set(param_find("PWM_MAIN_FUNC7"), &motor_5), 0);
	const float moment = .05f;
	ASSERT_EQ(param_set(param_find("CA_ROTOR4_KM"), &moment), 0);
	ASSERT_TRUE(updateConfiguration());
	expectQuadOnly(_baseline);
}
