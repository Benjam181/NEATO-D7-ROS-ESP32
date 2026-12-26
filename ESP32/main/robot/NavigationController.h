#pragma once

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "Movements.h"
#include "RescueNavigationLogic.h"

namespace robot {

class NavigationController {
public:
    explicit NavigationController(motor::Movements &movements);

    void init();
    void set_remote_client_connected(bool connected);
    void update();

private:
    bool has_front_obstacle() const;
    bool is_limit_active(gpio_num_t pin) const;
    int16_t random_turn_angle() const;

    motor::Movements &movements_;
    gpio_num_t front_left_pin_;
    gpio_num_t front_right_pin_;
    std::atomic<bool> remote_client_connected_;
    bool rescue_enabled_;
    RescueNavigationLogic rescue_logic_;
};

}
