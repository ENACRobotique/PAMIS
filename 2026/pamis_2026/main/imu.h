#pragma once
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "lsm6dsl.h"

void imu_init(i2c_master_bus_handle_t bus_handle);
esp_err_t imu_calibrate(int32_t sample_count = LSM6DSL_CALIB_DEFAULT_SAMPLES);
bool imu_is_calibrated(void);
lsm6dsl_gyro_bias_t imu_get_gyro_bias(void);
float imu_get_heading_deg(void);
float imu_get_heading_rad(void);
void imu_reset_heading(float angle_deg = 0.0f);
