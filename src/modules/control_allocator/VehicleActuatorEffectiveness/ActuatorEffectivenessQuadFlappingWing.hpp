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

#pragma once

#include "ActuatorEffectivenessMultirotor.hpp"

#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/failure_detector_status.h>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/vehicle_land_detected.h>

class ActuatorEffectivenessQuadFlappingWing : public ActuatorEffectivenessMultirotor
{
public:
	explicit ActuatorEffectivenessQuadFlappingWing(ModuleParams *parent)
		: ActuatorEffectivenessMultirotor(parent) {}

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason reason) override;
	void redistributeLift(actuator_motors_s &motors, float thrust_z);
	void printLiftCheck() const;
	const char *name() const override { return "Quadrotor with flapping wing"; }

private:
	static constexpr int QuadMotorCount = 4;
	static constexpr int WingMotor = QuadMotorCount;
	static constexpr int MotorCount = QuadMotorCount + 1;
	static constexpr int KnobChannel = 14;

	static bool readLiftKnob(uORB::Subscription &subscription, rc_channels_s &rc);
	float requestedWingShare(float knob) const;
	void redistributeCollective(actuator_motors_s &motors, float wing_share) const;

	matrix::Vector<float, QuadMotorCount> _rotor_ct{};
	matrix::Vector<float, QuadMotorCount> _quad_offload_per_lift{};
	float _wing_ct{0.f};
	int _wing_pwm_channel{0};

	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _rc_channels_sub{ORB_ID(rc_channels)};
	uORB::Subscription _failure_sub{ORB_ID(failure_detector_status)};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::CA_FLAP_MAX>) _param_ca_flap_max
	)
};
