#pragma once

#include <cstdint>

namespace motor {

class PID {
public:
    PID(float kp, float ki, float kd, float dt, float u_min, float u_max);

    uint8_t compute(uint8_t setpoint, uint8_t measured_value);
    float compute_signed_error(float error);
    uint8_t low_pass_filter(uint8_t input, uint8_t previous_output, float alpha);
    void reset();

private:
    float compute_error(float error);

    float kp_;
    float ki_;
    float kd_;
    float dt_;
    float u_min_;
    float u_max_;
    float integral_;
    float previous_error_;
    float anti_windup_;
};

}
