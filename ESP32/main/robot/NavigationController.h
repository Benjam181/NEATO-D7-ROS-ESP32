#pragma once

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "Movements.h"

namespace robot {

class NavigationController {
public:
    explicit NavigationController(motor::Movements &movements);

    void init();
    void set_remote_client_connected(bool connected);
    void update();

private:
    enum class State {
        Idle,
        Advancing,
        BackingUp,
        Rotating,
    };

    bool has_front_obstacle() const;
    bool is_limit_active(gpio_num_t pin) const;
    void start_advancing();
    void start_random_rotation();

    motor::Movements &movements_;
    gpio_num_t front_left_pin_;
    gpio_num_t front_right_pin_;
    std::atomic<bool> remote_client_connected_;
    bool last_remote_client_connected_;
    bool rescue_enabled_;
    State state_;
    int64_t state_started_at_us_;
};

}
