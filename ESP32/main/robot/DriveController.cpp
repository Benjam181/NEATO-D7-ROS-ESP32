#include "DriveController.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

namespace motor {

namespace {
constexpr char TAG[] = "drive_controller";
constexpr uint32_t CONTROL_PERIOD_MS = 10;
}

DriveController::DriveController()
    : left_encoder_(GPIO_NUM_47),
      right_encoder_(GPIO_NUM_1),
      left_pid_(2.0f, 10.0f, 0.0f, 0.01f, 0.0f, 255.0f),
      right_pid_(2.0f, 10.0f, 0.0f, 0.01f, 0.0f, 255.0f),
      left_wheel_(GPIO_NUM_4, GPIO_NUM_5, LEDC_CHANNEL_0, LEDC_CHANNEL_1,
                  left_encoder_, left_pid_),
      right_wheel_(GPIO_NUM_8, GPIO_NUM_18, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
                   right_encoder_, right_pid_),
      movements_(left_wheel_, right_wheel_),
      navigation_(movements_),
      movements_mutex_(nullptr)
{
}

esp_err_t DriveController::start()
{
    ledc_timer_config_t timer_config{};
    timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_config.duty_resolution = LEDC_TIMER_8_BIT;
    timer_config.timer_num = LEDC_TIMER_0;
    timer_config.freq_hz = 1000;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK) {
        return err;
    }
    err = left_encoder_.init();
    if (err != ESP_OK) {
        return err;
    }
    err = right_encoder_.init();
    if (err != ESP_OK) {
        return err;
    }
    err = left_wheel_.init();
    if (err != ESP_OK) {
        return err;
    }
    err = right_wheel_.init();
    if (err != ESP_OK) {
        return err;
    }

    // Use a mutex to protect access to the Movements object, which is shared between the control loop and the network command handlers.
    movements_mutex_ = xSemaphoreCreateMutex();
    if (movements_mutex_ == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    navigation_.init();
    if (xTaskCreate(control_task, "drive_control", 4096, this, 5, nullptr) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void DriveController::move_straight(uint8_t speed, bool forward)
{
    if (xSemaphoreTake(movements_mutex_, portMAX_DELAY) == pdTRUE) {
        movements_.move_straight(speed, forward);
        xSemaphoreGive(movements_mutex_);
    }
}

void DriveController::rotate(int16_t degrees)
{
    if (xSemaphoreTake(movements_mutex_, portMAX_DELAY) == pdTRUE) {
        movements_.rotate(degrees);
        xSemaphoreGive(movements_mutex_);
    }
}

void DriveController::stop()
{
    if (xSemaphoreTake(movements_mutex_, portMAX_DELAY) == pdTRUE) {
        movements_.stop();
        xSemaphoreGive(movements_mutex_);
    }
}

void DriveController::set_remote_client_connected(bool connected)
{
    navigation_.set_remote_client_connected(connected);
}

EncoderTelemetry DriveController::get_telemetry() const
{
    EncoderTelemetry telemetry{};
    telemetry.left_pulses = left_wheel_.get_pulse_count();
    telemetry.left_speed = left_wheel_.get_measured_speed();
    telemetry.right_pulses = right_wheel_.get_pulse_count();
    telemetry.right_speed = right_wheel_.get_measured_speed();
    return telemetry;
}

void DriveController::control_task(void *arg)
{
    static_cast<DriveController *>(arg)->run_control_loop();
}

void DriveController::run_control_loop()
{
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        if (xSemaphoreTake(movements_mutex_, portMAX_DELAY) == pdTRUE) {
            navigation_.update();
            movements_.update_control_loop();
            xSemaphoreGive(movements_mutex_);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

}
