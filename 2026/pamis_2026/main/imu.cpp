#include "imu.h"
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lms6dsl_reg.h"
#include "lsm6dsl.h"
#include "utils.h"
#include <esp_log.h>

static constexpr uint8_t IMU_I2C_ADDRESS = 0x6A;
static constexpr double GYRO_SAMPLE_RATE_HZ = 833.0;
static constexpr double GYRO_DPS_PER_COUNT = 0.00875;
static constexpr char TAG[] = "imu";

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
    double heading_deg = 0.0;

    while (true) {
        int64_t gyro_z_sum = 0;
        size_t samples_read = 0;
        imu_data_t latest_sample{};
        size_t count;
        do {
            esp_err_t err = lsm6dsl_read_fifo(samples, sizeof(samples) / sizeof(samples[0]), &count);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "FIFO read failed: %s", esp_err_to_name(err));
                break;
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

        // Each FIFO sample represents one sensor period.
        heading_deg += static_cast<double>(gyro_z_sum) * GYRO_DPS_PER_COUNT / GYRO_SAMPLE_RATE_HZ;
        while (heading_deg >= 360.0) {
            heading_deg -= 360.0;
        }
        while (heading_deg < 0.0) {
            heading_deg += 360.0;
        }
        ESP_LOGI(TAG, "Gyro heading: %.4f deg, samples: %u, raw XYZ: %d %d %d, Z sum: %lld",
                 heading_deg, static_cast<unsigned>(samples_read),
                 latest_sample.gx, latest_sample.gy, latest_sample.gz,
                 static_cast<long long>(gyro_z_sum));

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

void imu_init(i2c_master_bus_handle_t bus_handle)
{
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
