#include "Wheel.h"

#include <cstddef>

#include "esp_log.h"

namespace motor {

namespace {
constexpr char TAG[] = "motor_wheel";
constexpr ledc_mode_t PWM_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t PWM_TIMER = LEDC_TIMER_0;
}

Wheel::Wheel(gpio_num_t pwm_pin_1,
             gpio_num_t pwm_pin_2,
             ledc_channel_t channel_1,
             ledc_channel_t channel_2,
             Encoder &encoder,
             PID &pid)
    : pwm_pin_1_(pwm_pin_1),
      pwm_pin_2_(pwm_pin_2),
      channel_1_(channel_1),
      channel_2_(channel_2),
      encoder_(encoder),
      pid_(pid),
      previous_speed_(0),
      measured_speed_(0),
      target_speed_(0),
      target_clockwise_(true),
      target_initialized_(false)
{
}

esp_err_t Wheel::init()
{
    const gpio_num_t pins[] = {pwm_pin_1_, pwm_pin_2_};
    const ledc_channel_t channels[] = {channel_1_, channel_2_};

    for (size_t i = 0; i < 2; ++i) {
        ledc_channel_config_t config{};
        config.gpio_num = static_cast<int>(pins[i]);
        config.speed_mode = PWM_MODE;
        config.channel = channels[i];
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = PWM_TIMER;
        config.duty = 0;
        config.hpoint = 0;

        const esp_err_t err = ledc_channel_config(&config);
        if (err != ESP_OK) {
            return err;
        }
    }

    return ESP_OK;
}

void Wheel::set_target_speed(uint8_t target_speed, bool clockwise)
{
    target_speed_.store(target_speed, std::memory_order_relaxed);
    target_clockwise_.store(clockwise, std::memory_order_relaxed);
    target_initialized_.store(true, std::memory_order_relaxed);
}

void Wheel::update_control()
{
    if (!target_initialized_.load(std::memory_order_relaxed)) {
        return;
    }

    const uint8_t measured_speed =
        pid_.low_pass_filter(encoder_.get_motor_speed(), previous_speed_, 0.05f);
    previous_speed_ = measured_speed;
    measured_speed_.store(measured_speed, std::memory_order_relaxed);

    const uint8_t output = pid_.compute(
        target_speed_.load(std::memory_order_relaxed), measured_speed);
    rotate(output, target_clockwise_.load(std::memory_order_relaxed));
}

void Wheel::stop()
{
    esp_err_t err = ledc_set_duty(PWM_MODE, channel_1_, 0);
    if (err == ESP_OK) {
        err = ledc_update_duty(PWM_MODE, channel_1_);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to stop PWM channel %d: %s",
                 channel_1_, esp_err_to_name(err));
    }

    err = ledc_set_duty(PWM_MODE, channel_2_, 0);
    if (err == ESP_OK) {
        err = ledc_update_duty(PWM_MODE, channel_2_);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to stop PWM channel %d: %s",
                 channel_2_, esp_err_to_name(err));
    }

    pid_.reset();
    target_speed_.store(0, std::memory_order_relaxed);
    target_initialized_.store(false, std::memory_order_relaxed);
    previous_speed_ = 0;
    measured_speed_.store(0, std::memory_order_relaxed);
}

uint32_t Wheel::get_pulse_count() const
{
    return encoder_.get_pulse_count();
}

uint8_t Wheel::get_measured_speed() const
{
    return measured_speed_.load(std::memory_order_relaxed);
}

void Wheel::rotate(uint8_t speed, bool clockwise)
{
    const ledc_channel_t active_channel = clockwise ? channel_1_ : channel_2_;
    const ledc_channel_t inactive_channel = clockwise ? channel_2_ : channel_1_;

    esp_err_t err = ledc_set_duty(PWM_MODE, inactive_channel, 0);
    if (err == ESP_OK) {
        err = ledc_update_duty(PWM_MODE, inactive_channel);
    }
    if (err == ESP_OK) {
        err = ledc_set_duty(PWM_MODE, active_channel, speed);
    }
    if (err == ESP_OK) {
        err = ledc_update_duty(PWM_MODE, active_channel);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update motor PWM: %s", esp_err_to_name(err));
    }
}

}
