#include "imu.h"
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lsm6dsl_reg.h"
#include "lsm6dsl.h"
#include "utils.h"
#include <esp_log.h>
#include <math.h>

static constexpr uint8_t IMU_I2C_ADDRESS = 0x6A;
static constexpr double GYRO_SAMPLE_RATE_HZ = LSM6DSL_GYRO_ODR_HZ;
static constexpr double GYRO_DPS_PER_COUNT = LSM6DSL_GYRO_DPS_PER_LSB;
static constexpr char TAG[] = "imu";

static SemaphoreHandle_t imu_mutex = nullptr;
static lsm6dsl_gyro_bias_t gyro_bias = {};
static bool gyro_calibrated = false;
static double gyro_heading_deg = 0.0;

static double normalize_heading_deg(double angle_deg)
{
    while (angle_deg >= 360.0) {
        angle_deg -= 360.0;
    }
    while (angle_deg < 0.0) {
        angle_deg += 360.0;
    }
    return angle_deg;
}

imu_data_t imu_data_buffer[IMU_DATA_NB];
int imu_data_write_index = 0;
int imu_data_read_index = 0;

// ISR disabled for the polling test.
/*
static void imu_interrupt(void *arg)
{
    BaseType_t task_woken = pdFALSE;
    vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(arg), &task_woken);
    if (task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}
*/

static void read_imu_fifo()
{
    imu_data_t samples[16];

    while (true) {
        int64_t gyro_z_sum = 0;
        size_t samples_read = 0;
        imu_data_t latest_sample{};
        size_t count;
        bool overrun = false;
        double heading_snapshot = 0.0;

        xSemaphoreTake(imu_mutex, portMAX_DELAY);
        do {
            esp_err_t err = lsm6dsl_read_fifo(samples, sizeof(samples) / sizeof(samples[0]), &count, &overrun);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "FIFO read failed: %s", esp_err_to_name(err));
                break;
            }
            if (overrun) {
                ESP_LOGW(TAG, "FIFO overrun detected");
            }

            if (count != 0) {
                samples_read += count;
                latest_sample = samples[count - 1];
            }

            for (size_t i = 0; i < count; ++i) {
                gyro_z_sum += samples[i].gz;
                imu_data_buffer[imu_data_write_index] = samples[i];
                imu_data_write_index = (imu_data_write_index + 1) % IMU_DATA_NB;
            }
        } while (count != 0);

        if (samples_read != 0) {
            // Subtract the exact batch bias before scaling to avoid per-sample rounding drift.
            const double net_z = static_cast<double>(gyro_z_sum) -
                                 static_cast<double>(samples_read) * static_cast<double>(gyro_bias.gz);
            gyro_heading_deg = normalize_heading_deg(
                gyro_heading_deg + net_z * GYRO_DPS_PER_COUNT / GYRO_SAMPLE_RATE_HZ);
        }
        heading_snapshot = gyro_heading_deg;
        xSemaphoreGive(imu_mutex);

        ESP_LOGI(TAG, "Gyro heading: %.4f deg, samples: %u, raw XYZ: %d %d %d",
                 heading_snapshot, static_cast<unsigned>(samples_read),
                 latest_sample.gx, latest_sample.gy, latest_sample.gz);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void read_imu(void*)
{
    utils::sleep(20);

    // Wait until the sensor responds with the expected device ID.
    while (true) {
        uint8_t who_am_i = 0;
        if (lsm6dsl_read_who_am_i(&who_am_i) == ESP_OK &&
            who_am_i == LSM6DSL_WHO_AM_I) {
            break;
        }
        utils::sleep(100);
    }

    read_imu_fifo();
}

esp_err_t imu_calibrate(int32_t sample_count)
{
    if (sample_count <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (imu_mutex == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    lsm6dsl_gyro_bias_t new_bias = {};
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    esp_err_t err = lsm6dsl_calibrate_gyro(&new_bias, static_cast<size_t>(sample_count));
    if (err == ESP_OK) {
        gyro_bias = new_bias;
        gyro_calibrated = true;
    }
    xSemaphoreGive(imu_mutex);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Gyro calibrated (%ld samples): bias XYZ = %.3f %.3f %.3f counts",
                 static_cast<long>(sample_count), new_bias.gx, new_bias.gy, new_bias.gz);
    } else {
        ESP_LOGW(TAG, "Gyro calibration failed: %s", esp_err_to_name(err));
    }
    return err;
}

bool imu_is_calibrated(void)
{
    if (imu_mutex == nullptr) {
        return false;
    }
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    const bool calibrated = gyro_calibrated;
    xSemaphoreGive(imu_mutex);
    return calibrated;
}

lsm6dsl_gyro_bias_t imu_get_gyro_bias(void)
{
    lsm6dsl_gyro_bias_t bias = {};
    if (imu_mutex == nullptr) {
        return bias;
    }
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    bias = gyro_bias;
    xSemaphoreGive(imu_mutex);
    return bias;
}

float imu_get_heading_deg(void)
{
    if (imu_mutex == nullptr) {
        return 0.0f;
    }
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    const float heading = static_cast<float>(gyro_heading_deg);
    xSemaphoreGive(imu_mutex);
    return heading;
}

float imu_get_heading_rad(void)
{
    return static_cast<float>(static_cast<double>(imu_get_heading_deg()) * (M_PI / 180.0));
}

void imu_reset_heading(float angle_deg)
{
    if (imu_mutex == nullptr) {
        return;
    }
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    gyro_heading_deg = normalize_heading_deg(static_cast<double>(angle_deg));
    xSemaphoreGive(imu_mutex);
}

void imu_init(i2c_master_bus_handle_t bus_handle)
{
    if (imu_mutex == nullptr) {
        imu_mutex = xSemaphoreCreateMutex();
        if (imu_mutex == nullptr) {
            ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
        }
    }

    ESP_ERROR_CHECK(lsm6dsl_init(bus_handle, IMU_I2C_ADDRESS, IMU_INT));
    ESP_ERROR_CHECK(gpio_intr_disable(IMU_INT));

    /*
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }
    TaskHandle_t task = nullptr;
    */

    if (xTaskCreate(read_imu, "Read_imu", configMINIMAL_STACK_SIZE + 1024, nullptr, 1, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    ESP_LOGI("IMU", "IMU is init");

    /*
    To restore ISR mode, remove gpio_intr_disable() and pass &task to xTaskCreate().
    ESP_ERROR_CHECK(gpio_set_intr_type(IMU_INT, GPIO_INTR_POSEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add(IMU_INT, imu_interrupt, task));
    */
}
