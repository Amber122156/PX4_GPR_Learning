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

#include "ActuatorEffectivenessQuadFlappingWing.hpp"

#include <drivers/drv_hrt.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

using namespace matrix;

bool ActuatorEffectivenessQuadFlappingWing::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason reason)
{
	if (reason == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
		return false;
	}

	const auto &geometry = _mc_rotors.geometry();
	auto &matrix = configuration.effectiveness_matrices[0];
	configuration.actuatorsAdded(ActuatorType::MOTORS,
				     ActuatorEffectivenessRotors::computeEffectivenessMatrix(geometry, matrix, 0, QuadMotorCount));

	_wing_ct = 0.f;
	_wing_pwm_channel = 0;

	if (geometry.num_rotors != MotorCount) {
		return true;
	}

	// Reserve Motor 5 as a motor output. Only the four rotors take part in the PX4 mixer.
	configuration.addActuator(ActuatorType::MOTORS, Vector3f{}, Vector3f{});

	const auto &wing = geometry.rotors[WingMotor];

	if (!PX4_ISFINITE(wing.thrust_coef) || wing.thrust_coef <= FLT_EPSILON
	    || !(fabsf(wing.position(0)) <= FLT_EPSILON && fabsf(wing.position(1)) <= FLT_EPSILON)
	    || !(fabsf(wing.moment_ratio) <= FLT_EPSILON)
	    || !(fabsf(wing.axis(0)) <= FLT_EPSILON && fabsf(wing.axis(1)) <= FLT_EPSILON)
	    || !(wing.axis(2) < -FLT_EPSILON)) {
		return true;
	}

	// Require a unique motor mapping on the MicoAir S5-S8 outputs.
	int pwm_channel = 0;

	for (int channel = 1; channel <= 10; ++channel) {
		char name[18];
		snprintf(name, sizeof(name), "PWM_MAIN_FUNC%d", channel);
		int32_t function = 0;

		if (param_get(param_find(name), &function) == 0
		    && function == actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1 + WingMotor) {
			if (pwm_channel != 0 || channel < 5 || channel > 8) {
				return true;
			}

			// SITL has no physical timer parameters.
			snprintf(name, sizeof(name), "PWM_MAIN_TIM%d", channel < 7 ? 1 : 2);
			const param_t timer = param_find(name);
			int32_t pwm_rate = 0;

			if (timer != PARAM_INVALID && (param_get(timer, &pwm_rate) != 0 || pwm_rate <= 0)) {
				return true;
			}

			pwm_channel = channel;
		}
	}

	if (pwm_channel == 0) {
		return true;
	}

	const Matrix<float, NUM_AXES, QuadMotorCount> quad = matrix.slice<NUM_AXES, QuadMotorCount>(0, 0);
	SquareMatrix<float, QuadMotorCount> primary_axes;
	primary_axes.row(0) = quad.row(ROLL);
	primary_axes.row(1) = quad.row(PITCH);
	primary_axes.row(2) = quad.row(YAW);
	primary_axes.row(3) = quad.row(THRUST_Z);
	SquareMatrix<float, QuadMotorCount> inverse;

	if (!inv(primary_axes, inverse)) {
		return true;
	}

	Vector<float, QuadMotorCount> unit_lift{};
	unit_lift(3) = -1.f;
	const Vector<float, QuadMotorCount> offload = inverse * unit_lift;
	Vector<float, NUM_AXES> residual = quad * offload;
	residual(THRUST_Z) += 1.f;

	// Only enable the redistribution if collective can be removed without changing any moment.
	if (!(residual.norm() < 1e-4f)) {
		return true;
	}

	for (int i = 0; i < QuadMotorCount; ++i) {
		_rotor_ct(i) = -quad(THRUST_Z, i);

		if (!(_rotor_ct(i) > FLT_EPSILON && offload(i) > FLT_EPSILON)) {
			return true;
		}
	}

	_quad_offload_per_lift = offload;
	_wing_ct = wing.thrust_coef;
	_wing_pwm_channel = pwm_channel;
	return true;
}

bool ActuatorEffectivenessQuadFlappingWing::readLiftKnob(uORB::Subscription &subscription, rc_channels_s &rc)
{
	return subscription.copy(&rc) && !rc.signal_lost && rc.channel_count > KnobChannel
	       && rc.timestamp != 0 && hrt_elapsed_time(&rc.timestamp) <= 500_ms
	       && PX4_ISFINITE(rc.channels[KnobChannel]);
}

float ActuatorEffectivenessQuadFlappingWing::requestedWingShare(float knob) const
{
	const float share_max = _param_ca_flap_max.get();

	if (!PX4_ISFINITE(share_max)) {
		return 0.f;
	}

	return math::constrain((knob + 1.f) * 0.5f, 0.f, 1.f)
	       * math::constrain(share_max * 0.01f, 0.f, 1.f);
}

void ActuatorEffectivenessQuadFlappingWing::redistributeLift(actuator_motors_s &motors, float thrust_z)
{
	const bool wing_available = PX4_ISFINITE(motors.control[WingMotor]);
	motors.control[WingMotor] = NAN;

	if (!wing_available || _wing_ct <= FLT_EPSILON || !(thrust_z < -FLT_EPSILON)
	    || (motors.reversible_flags & ((1u << MotorCount) - 1))) {
		return;
	}

	actuator_armed_s armed{};
	vehicle_land_detected_s land{};
	failure_detector_status_s failure{};

	if (!_armed_sub.copy(&armed) || !armed.armed || armed.lockdown || armed.kill || armed.termination
	    || armed.in_esc_calibration_mode || !_land_detected_sub.copy(&land) || land.landed
	    || (_failure_sub.copy(&failure) && (failure.fd_motor || failure.motor_stop_mask != 0))) {
		return;
	}

	rc_channels_s rc{};

	if (readLiftKnob(_rc_channels_sub, rc)) {
		redistributeCollective(motors, requestedWingShare(rc.channels[KnobChannel]));
	}
}

void ActuatorEffectivenessQuadFlappingWing::redistributeCollective(actuator_motors_s &motors,
		float wing_share) const
{
	if (wing_share <= FLT_EPSILON) {
		return;
	}

	float quad_lift = 0.f;
	float max_transfer = _wing_ct;

	for (int i = 0; i < QuadMotorCount; ++i) {
		const float output = motors.control[i];

		if (!PX4_ISFINITE(output) || output <= FLT_EPSILON) {
			return;
		}

		quad_lift += _rotor_ct(i) * output;
		max_transfer = math::min(max_transfer, output / _quad_offload_per_lift(i));
	}

	// Transfer the requested fraction of collective, limited by available motor outputs.
	const float transfer = math::min(quad_lift * wing_share, max_transfer);

	if (transfer <= FLT_EPSILON) {
		return;
	}

	for (int i = 0; i < QuadMotorCount; ++i) {
		motors.control[i] = math::max(0.f, motors.control[i] - _quad_offload_per_lift(i) * transfer);
	}

	motors.control[WingMotor] = transfer / _wing_ct;
}

void ActuatorEffectivenessQuadFlappingWing::printLiftCheck() const
{
	// The shell uses its own subscription and runs the calculation on a local motor setpoint.
	uORB::Subscription rc_sub{ORB_ID(rc_channels)};
	rc_channels_s rc{};

	if (_wing_pwm_channel != 0) {
		PX4_INFO("Wing check: Motor 5 on PWM%d, capacity CT %.2f, share max %.1f%%",
			 _wing_pwm_channel, (double)_wing_ct, (double)_param_ca_flap_max.get());

	} else {
		PX4_WARN("Wing check: invalid motor mapping or geometry");
	}

	if (!readLiftKnob(rc_sub, rc)) {
		PX4_WARN("Wing check: CH15 unavailable (channels %u, signal lost %u, fresh %u)",
			 (unsigned)rc.channel_count, (unsigned)rc.signal_lost,
			 (unsigned)(rc.timestamp != 0 && hrt_elapsed_time(&rc.timestamp) <= 500_ms));
		return;
	}

	PX4_INFO("Wing check: CH15 %.3f", (double)rc.channels[KnobChannel]);

	if (_wing_pwm_channel == 0) {
		return;
	}

	const float wing_share = requestedWingShare(rc.channels[KnobChannel]);
	float preview_lift = 0.f;
	actuator_motors_s preview{};

	for (int i = 0; i < QuadMotorCount; ++i) {
		preview.control[i] = 0.5f;
		preview_lift += _rotor_ct(i) * preview.control[i];
	}

	redistributeCollective(preview, wing_share);
	const float feasible_share = PX4_ISFINITE(preview.control[WingMotor])
				     ? preview.control[WingMotor] * _wing_ct / preview_lift : 0.f;
	PX4_INFO("Wing check: requested share %.1f%%, feasible preview %.1f%%",
		 (double)(wing_share * 100.f), (double)(feasible_share * 100.f));
	PX4_INFO("Wing preview only (0.5 baseline): M1 %.3f M2 %.3f M3 %.3f M4 %.3f M5 %.3f",
		 (double)preview.control[0], (double)preview.control[1], (double)preview.control[2],
		 (double)preview.control[3], (double)preview.control[WingMotor]);
}
