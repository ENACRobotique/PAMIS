#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM6DSL_SENSOR_ODR  LSM6DSL_ODR_833Hz
#define LSM6DSL_FIFO_ODR    LSM6DSL_FIFO_CTRL5_ODR_833Hz

// Raw signed gyroscope counts. Multiply by 0.00875 for degrees/s at the configured range.
typedef struct {
    int16_t gx;
    int16_t gy;
    int16_t gz;
} imu_data_t;

esp_err_t lsm6dsl_init(i2c_master_bus_handle_t bus, uint8_t address, gpio_num_t int_pin);
esp_err_t lsm6dsl_read_who_am_i(uint8_t *id);
// Read up to capacity complete samples. Gyroscope is in degrees/s, acceleration in g.
esp_err_t lsm6dsl_read_fifo(imu_data_t *samples, size_t capacity, size_t *count);

#ifdef __cplusplus
}
#endif

#define IMU_DATA_NB 240

extern imu_data_t imu_data_buffer[IMU_DATA_NB];
extern int imu_data_write_index;
extern int imu_data_read_index;
