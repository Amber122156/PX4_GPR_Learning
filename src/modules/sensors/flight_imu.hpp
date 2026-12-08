#pragma once

#include <cstdint>

namespace flight_imu
{
constexpr bool gyro_allowed(uint32_t device_id)
{
#if defined(BOARD_FLIGHT_IMU_BMI088)
	return device_id == 6684690;
#else
	(void)device_id;
	return true;
#endif
}

constexpr bool accel_allowed(uint32_t device_id)
{
#if defined(BOARD_FLIGHT_IMU_BMI088)
	return device_id == 6946834;
#else
	(void)device_id;
	return true;
#endif
}
} // namespace flight_imu
