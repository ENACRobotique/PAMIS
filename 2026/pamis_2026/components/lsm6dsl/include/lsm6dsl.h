#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "lsm6dsl_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM6DSL_SENSOR_ODR       LSM6DSL_ODR_833Hz
#define LSM6DSL_FIFO_ODR         LSM6DSL_FIFO_CTRL5_ODR_833Hz
#define LSM6DSL_GYRO_ODR_HZ      833.0
#define LSM6DSL_GYRO_FS          LSM6DSL_GYRO_FS_500
#define LSM6DSL_GYRO_DPS_PER_LSB (LSM6DSL_GYRO_SENSITIVITY_500DPS / 1000.0)

#define LSM6DSL_GYRO_SETTLE_TIME_MS     100
#define LSM6DSL_CALIB_DEFAULT_SAMPLES   1600 //~ 2s at 833Hz
#define LSM6DSL_CALIB_MAX_SPREAD_COUNTS 100

// Raw signed gyroscope counts. Multiply by LSM6DSL_GYRO_DPS_PER_LSB for degrees/s at the configured ±500 dps range.
typedef struct {
    int16_t gx;
    int16_t gy;
    int16_t gz;
} imu_data_t;

// Gyroscope zero-rate bias in raw LSB counts.
typedef struct {
    float gx;
    float gy;
    float gz;
} lsm6dsl_gyro_bias_t;

esp_err_t lsm6dsl_init(i2c_master_bus_handle_t bus, uint8_t address, gpio_num_t int_pin);
esp_err_t lsm6dsl_read_who_am_i(uint8_t *id);
esp_err_t lsm6dsl_reset_fifo(void);
// Read up to capacity complete raw gyroscope samples from the FIFO.
// If overrun is non-NULL, it is set to true when the FIFO overrun flag is active.
esp_err_t lsm6dsl_read_fifo(imu_data_t *samples, size_t capacity, size_t *count, bool *overrun);
// Collect sample_count stationary FIFO samples and compute the per-axis raw gyroscope bias.
// Returns ESP_ERR_INVALID_STATE if motion or FIFO overrun is detected during calibration.
esp_err_t lsm6dsl_calibrate_gyro(lsm6dsl_gyro_bias_t *bias, size_t sample_count);

#ifdef __cplusplus
}
#endif

#define IMU_DATA_NB 240

extern imu_data_t imu_data_buffer[IMU_DATA_NB];
extern int imu_data_write_index;
extern int imu_data_read_index;
