#include "lsm6dsl.h"
#include "lsm6dsl_reg.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>

#define LSM6_DSL_FIFO_WORD_CAPACITY 2048
#define LSM6_DSL_WORDS_PER_SAMPLE 3
#define LSM6_DSL_BYTES_PER_SAMPLE (LSM6_DSL_WORDS_PER_SAMPLE * 2)
#define LSM6_DSL_MAX_SAMPLES 16

static i2c_master_dev_handle_t device_handle;

static esp_err_t writeRegister(uint8_t addr, uint8_t value)
{
    const uint8_t data[] = {addr, value};
    return i2c_master_transmit(device_handle, data, sizeof(data), 100);
}

static esp_err_t read_registers(uint8_t addr, uint8_t *data, size_t size)
{
    return i2c_master_transmit_receive(device_handle, &addr, 1, data, size, 100);
}

esp_err_t lsm6dsl_init(i2c_master_bus_handle_t bus, uint8_t address, gpio_num_t int_pin)
{
    //Initialisation I2C and GPIO for IMU_INT PIN
  const i2c_device_config_t config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = address,
    .scl_speed_hz = 400000,
  };

  esp_err_t err = i2c_master_bus_add_device(bus, &config, &device_handle);
  if (err != ESP_OK) {
        return err;
    }

    if (!GPIO_IS_VALID_GPIO(int_pin)) {
        return ESP_ERR_INVALID_ARG;
    }

    const gpio_config_t interrupt_config = {
        .pin_bit_mask = 1ULL << int_pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    err = gpio_config(&interrupt_config);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t who_am_i = 0;
    err = lsm6dsl_read_who_am_i(&who_am_i);
    if (err != ESP_OK) {
        return err;
    }
    if (who_am_i != LSM6DSL_WHO_AM_I) {
        return ESP_ERR_INVALID_RESPONSE;
    }

  // configure IMU

  writeRegister(LSM6DSL_CTRL1_XL, 0x00); // disable accelerometer
  writeRegister(LSM6DSL_CTRL2_G, LSM6DSL_SENSOR_ODR | LSM6DSL_GYRO_FS); // Set the gyroscope output data rate and ±500 degrees/s range.
  writeRegister(LSM6DSL_CTRL3_C, LSM6DSL_BDU_BLOCK_UPDATE | LSM6DSL_IF_INC_ENABLED); // Hold output bytes until both are read and auto-increment register addresses during burst transfers.

  writeRegister(LSM6DSL_FIFO_CTRL1, 60); // Set the low eight bits of the FIFO watermark to 60 words (120 bytes).
  writeRegister(LSM6DSL_FIFO_CTRL2, 0); // Clear the upper watermark bits and leave temperature and pedometer FIFO options disabled.
  writeRegister(LSM6DSL_FIFO_CTRL3, LSM6DSL_GYRO_FIFO_CTRL3_DEC_1); // Store only gyroscope in the FIFO without decimation.
  writeRegister(LSM6DSL_FIFO_CTRL4, 0); // others FIFO settings
  writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_CONTINUOUS); // Set FIFO rate and mode

  writeRegister(LSM6DSL_INT1_CTRL, LSM6DSL_INT1_CTRL_FTH | LSM6DSL_INT1_CTRL_FIFO_OVR | LSM6DSL_INT1_CTRL_FULL_FLAG); // Route FIFO watermark, overrun, and full flags to the INT1 pin.

    return lsm6dsl_reset_fifo();
}

esp_err_t lsm6dsl_read_who_am_i(uint8_t *id)
{
    return read_registers(LSM6DSL_WHO_AM_I_REG, id, 1);
}

esp_err_t lsm6dsl_reset_fifo(void)
{
    esp_err_t err = writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_BYPASS);
    if (err != ESP_OK) {
        return err;
    }
    return writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_CONTINUOUS);
}

static int16_t decode_word(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

esp_err_t lsm6dsl_read_fifo(imu_data_t *samples, size_t capacity, size_t *count, bool *overrun)
{

    uint8_t data[(LSM6_DSL_MAX_SAMPLES + 1) * LSM6_DSL_BYTES_PER_SAMPLE];
    uint8_t status[4]; //Reads LSM6DSL_FIFO_STATUS1 TO LSM6DSL_FIFO_STATUS4

    if (samples == NULL || count == NULL || capacity == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *count = 0;
    if (overrun != NULL) {
        *overrun = false;
    }

    //Checking state of the FIFO
    esp_err_t err = read_registers(LSM6DSL_FIFO_STATUS1, status, sizeof(status));
    if (err != ESP_OK) {
        return err;
    }

    if (overrun != NULL) {
        *overrun = (status[1] & LSM6DSL_FIFO_STATUS2_OVR) != 0;
    }

    // IF FIFO_EMPTY
    if (status[1] & LSM6DSL_FIFO_STATUS2_EMPTY) {
        return ESP_OK;
    }

    uint16_t nb_unread = status[0] | ((status[1] & 0x07) << 8);
    const unsigned full_overrun = LSM6DSL_FIFO_STATUS2_FULL_SMART | LSM6DSL_FIFO_STATUS2_OVR;
    // At 2048 words, the 11-bit count wraps to zero with both flags set.
    if (nb_unread == 0 && (status[1] & full_overrun) == full_overrun) {
        nb_unread = LSM6_DSL_FIFO_WORD_CAPACITY;
    }

    const uint16_t pattern = status[2] | ((status[3] & 0x03) << 8);
    if (pattern >= LSM6_DSL_WORDS_PER_SAMPLE) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const uint16_t skip_words =
        (LSM6_DSL_WORDS_PER_SAMPLE - pattern) % LSM6_DSL_WORDS_PER_SAMPLE;
    if (nb_unread < skip_words + LSM6_DSL_WORDS_PER_SAMPLE) {
        return ESP_OK;
    }

    uint16_t samples_to_read = (nb_unread - skip_words) / LSM6_DSL_WORDS_PER_SAMPLE;
    if (samples_to_read > capacity) {
        samples_to_read = capacity;
    }
    if (samples_to_read > LSM6_DSL_MAX_SAMPLES) {
        samples_to_read = LSM6_DSL_MAX_SAMPLES;
    }

    const uint16_t skip_bytes = skip_words * 2;
    const uint16_t bytes_to_read = skip_bytes + samples_to_read * LSM6_DSL_BYTES_PER_SAMPLE;
    err = read_registers(LSM6DSL_FIFO_DATA_OUT_L, data, bytes_to_read);
    if (err != ESP_OK) {
        return err;
    }

    for (size_t i = 0; i < samples_to_read; ++i) {
        const uint8_t *sample = data + skip_bytes + i * LSM6_DSL_BYTES_PER_SAMPLE;
        samples[i] = (imu_data_t){
            .gx = decode_word(sample),
            .gy = decode_word(sample + 2),
            .gz = decode_word(sample + 2 * 2),
        };
    }

    *count = samples_to_read;
    return ESP_OK;
}

esp_err_t lsm6dsl_calibrate_gyro(lsm6dsl_gyro_bias_t *bias, size_t sample_count)
{
    if (bias == NULL || sample_count == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    // Wait for gyroscope turn-on settling and flush any stale/transient FIFO samples.
    vTaskDelay(pdMS_TO_TICKS(LSM6DSL_GYRO_SETTLE_TIME_MS));
    esp_err_t err = lsm6dsl_reset_fifo();
    if (err != ESP_OK) {
        return err;
    }

    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;
    int32_t min_x = INT32_MAX, max_x = INT32_MIN;
    int32_t min_y = INT32_MAX, max_y = INT32_MIN;
    int32_t min_z = INT32_MAX, max_z = INT32_MIN;

    const uint32_t expected_ms = (uint32_t)((double)sample_count * 1000.0 / LSM6DSL_GYRO_ODR_HZ);
    const TickType_t timeout_ticks = pdMS_TO_TICKS(expected_ms * 2U + 500U);
    const TickType_t start_ticks = xTaskGetTickCount();

    imu_data_t samples[LSM6_DSL_MAX_SAMPLES];
    size_t collected = 0;

    while (collected < sample_count) {
        size_t remaining = sample_count - collected;
        size_t to_read = remaining < LSM6_DSL_MAX_SAMPLES ? remaining : LSM6_DSL_MAX_SAMPLES;
        size_t count = 0;
        bool overrun = false;

        err = lsm6dsl_read_fifo(samples, to_read, &count, &overrun);
        if (err != ESP_OK) {
            return err;
        }
        if (overrun) {
            return ESP_ERR_INVALID_STATE;
        }

        if (count == 0) {
            if ((xTaskGetTickCount() - start_ticks) > timeout_ticks) {
                return ESP_ERR_TIMEOUT;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        for (size_t i = 0; i < count; ++i) {
            const int32_t gx = samples[i].gx;
            const int32_t gy = samples[i].gy;
            const int32_t gz = samples[i].gz;

            sum_x += gx;
            sum_y += gy;
            sum_z += gz;

            if (gx < min_x) min_x = gx;
            if (gx > max_x) max_x = gx;
            if (gy < min_y) min_y = gy;
            if (gy > max_y) max_y = gy;
            if (gz < min_z) min_z = gz;
            if (gz > max_z) max_z = gz;
        }
        collected += count;
    }

    if ((max_x - min_x) > LSM6DSL_CALIB_MAX_SPREAD_COUNTS ||
        (max_y - min_y) > LSM6DSL_CALIB_MAX_SPREAD_COUNTS ||
        (max_z - min_z) > LSM6DSL_CALIB_MAX_SPREAD_COUNTS) {
        return ESP_ERR_INVALID_STATE;
    }

    bias->gx = (float)((double)sum_x / (double)sample_count);
    bias->gy = (float)((double)sum_y / (double)sample_count);
    bias->gz = (float)((double)sum_z / (double)sample_count);
    return ESP_OK;
}
