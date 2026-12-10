#include "lsm6dsl.h"
#include "lms6dsl_reg.h"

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

  // configure IMU

  writeRegister(LSM6DSL_CTRL1_XL, 0x00); // disable accelerometer
  writeRegister(LSM6DSL_CTRL2_G, LSM6DSL_SENSOR_ODR | LSM6DSL_GYRO_FS_250); // Set the gyroscope output data rate and ±250 degrees/s range.
  writeRegister(LSM6DSL_CTRL3_C, LSM6DSL_BDU_BLOCK_UPDATE | LSM6DSL_IF_INC_ENABLED); // Hold output bytes until both are read and auto-increment register addresses during burst transfers.

  writeRegister(LSM6DSL_FIFO_CTRL1, 60); // Set the low eight bits of the FIFO watermark to 60 words (120 bytes).
  writeRegister(LSM6DSL_FIFO_CTRL2, 0); // Clear the upper watermark bits and leave temperature and pedometer FIFO options disabled.
  writeRegister(LSM6DSL_FIFO_CTRL3, LSM6DSL_GYRO_FIFO_CTRL3_DEC_1); // Store only gyroscope in the FIFO without decimation.      // | LSM6DSL_ACC_FIFO_CTRL3_DEC_1);
  writeRegister(LSM6DSL_FIFO_CTRL4, 0); // others FIFO settings
  writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_CONTINUOUS); // Set FIFO rate and mode

  writeRegister(LSM6DSL_INT1_CTRL, LSM6DSL_INT1_CTRL_FTH | LSM6DSL_INT1_CTRL_FIFO_OVR | LSM6DSL_INT1_CTRL_FULL_FLAG); // Route FIFO watermark, overrun, and full flags to the INT1 pin.

  //Check FIFO and clear it if needed
  //if(gpio_get_level(int_pin) == 1) {
    // FIFO may be full, reset it
  //  writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_BYPASS);
  //  writeRegister(LSM6DSL_FIFO_CTRL5, LSM6DSL_FIFO_ODR | LSM6DSL_FIFO_CTRL5_MODE_CONTINUOUS);
  //}s
    return ESP_OK;
}

esp_err_t lsm6dsl_read_who_am_i(uint8_t *id)
{
    return read_registers(LSM6DSL_WHO_AM_I_REG, id, 1);
}

static int16_t decode_word(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

esp_err_t lsm6dsl_read_fifo(imu_data_t *samples, size_t capacity, size_t *count)
{

    uint8_t data[(LSM6_DSL_MAX_SAMPLES + 1) * LSM6_DSL_BYTES_PER_SAMPLE];
    uint8_t status[4]; //Reads LSM6DSL_FIFO_STATUS1 TO LSM6DSL_FIFO_STATUS4

    if (samples == NULL || count == NULL || capacity == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *count = 0;

    //Checking state of the FIFO
    esp_err_t err = read_registers(LSM6DSL_FIFO_STATUS1, status, sizeof(status));
    if (err != ESP_OK) {
        return err;
    }

    // IF FIFO_EMPTY
    if (status[1] & 0x10) {
        return ESP_OK;
    }

    uint16_t nb_unread = status[0] | ((status[1] & 0x07) << 8);
    const unsigned full_overrun = 0x20 | 0x40;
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
