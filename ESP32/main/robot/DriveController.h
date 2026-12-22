#pragma once

#include <cstdint>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "Encoder.h"
#include "Movements.h"
#include "NavigationController.h"
#include "PID.h"
#include "Wheel.h"

namespace motor {

struct EncoderTelemetry {
    uint32_t left_pulses;
    uint8_t left_speed;
    uint32_t right_pulses;
    uint8_t right_speed;
};

class DriveController {
public:
    DriveController();

    esp_err_t start();
    void move_straight(uint8_t speed, bool forward);
    void rotate(int16_t degrees);
    void stop();
    void set_remote_client_connected(bool connected);
    EncoderTelemetry get_telemetry() const;

private:
    static void control_task(void *arg);
    void run_control_loop();

    Encoder left_encoder_;
    Encoder right_encoder_;
    PID left_pid_;
    PID right_pid_;
    Wheel left_wheel_;
    Wheel right_wheel_;
    Movements movements_;
    robot::NavigationController navigation_;
    SemaphoreHandle_t movements_mutex_;
};

}
