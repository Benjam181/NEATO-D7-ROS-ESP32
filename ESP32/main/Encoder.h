#pragma once

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "esp_err.h"

namespace motor {

class Encoder {
public:
    explicit Encoder(gpio_num_t pin);

    esp_err_t init();
    uint32_t get_pulse_count() const;
    uint8_t get_motor_speed();

private:
    static void gpio_callback(void *arg);
    static uint8_t frequency_to_motor_speed(float frequency);

    gpio_num_t pin_;
    std::atomic<uint32_t> pulse_count_;
    uint32_t last_count_;
    int64_t last_time_us_;
};

}
