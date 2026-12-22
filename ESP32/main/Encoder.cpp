#include "Encoder.h"

#include "esp_timer.h"

namespace motor {

Encoder::Encoder(gpio_num_t pin)
    : pin_(pin),
      pulse_count_(0),
      last_count_(0),
      last_time_us_(0)
{
}

esp_err_t Encoder::init()
{
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << static_cast<unsigned>(pin_);
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_POSEDGE;

    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_isr_handler_add(pin_, gpio_callback, this);
    if (err == ESP_OK) {
        last_time_us_ = esp_timer_get_time();
    }
    return err;
}

uint32_t Encoder::get_pulse_count() const
{
    return pulse_count_.load(std::memory_order_relaxed);
}

uint8_t Encoder::get_motor_speed()
{
    const uint32_t current_count = pulse_count_.load(std::memory_order_relaxed);
    const int64_t current_time_us = esp_timer_get_time();
    const uint32_t delta_count = current_count - last_count_;
    const int64_t delta_time_us = current_time_us - last_time_us_;

    last_count_ = current_count;
    last_time_us_ = current_time_us;

    if (delta_time_us <= 0) {
        return 0;
    }

    const float frequency = static_cast<float>(delta_count) * 1000000.0f /
                            static_cast<float>(delta_time_us);
    return frequency_to_motor_speed(frequency);
}

void Encoder::gpio_callback(void *arg)
{
    auto *encoder = static_cast<Encoder *>(arg);
    encoder->pulse_count_.fetch_add(1, std::memory_order_relaxed);
}

uint8_t Encoder::frequency_to_motor_speed(float frequency)
{
    if (frequency <= 0.0f) {
        return 0;
    }

    const float speed = (frequency / 360.0f) * 255.0f;
    return static_cast<uint8_t>(speed > 255.0f ? 255.0f : speed);
}

}
