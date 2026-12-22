#pragma once

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "Encoder.h"
#include "PID.h"

namespace motor {

class Wheel {
public:
    Wheel(gpio_num_t pwm_pin_1,
          gpio_num_t pwm_pin_2,
          ledc_channel_t channel_1,
          ledc_channel_t channel_2,
          Encoder &encoder,
          PID &pid);

    esp_err_t init();
    void set_target_speed(uint8_t target_speed, bool clockwise);
    void update_control();
    void stop();

    uint32_t get_pulse_count() const;
    uint8_t get_measured_speed() const;

private:
    void rotate(uint8_t speed, bool clockwise);

    gpio_num_t pwm_pin_1_;
    gpio_num_t pwm_pin_2_;
    ledc_channel_t channel_1_;
    ledc_channel_t channel_2_;
    Encoder &encoder_;
    PID &pid_;
    uint8_t previous_speed_;
    std::atomic<uint8_t> measured_speed_;
    std::atomic<uint8_t> target_speed_;
    std::atomic<bool> target_clockwise_;
    std::atomic<bool> target_initialized_;
};

}
