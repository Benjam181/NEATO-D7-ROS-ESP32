#include "NavigationController.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "sdkconfig.h"

namespace robot {

namespace {
constexpr char TAG[] = "navigation";
constexpr uint8_t RESCUE_SPEED = 100;
constexpr uint32_t BACKUP_DURATION_MS = 300;
constexpr uint32_t ROTATION_TIMEOUT_MS = 5000;
constexpr int16_t MIN_TURN_ANGLE_DEGREES = 45;
constexpr int16_t MAX_TURN_ANGLE_DEGREES = 135;

#if CONFIG_ROBOT_RESCUE_NAVIGATION
bool valid_limit_pin(int pin)
{
    return GPIO_IS_VALID_GPIO(static_cast<gpio_num_t>(pin));
}
#endif
}

NavigationController::NavigationController(motor::Movements &movements)
    : movements_(movements),
      front_left_pin_(GPIO_NUM_NC),
      front_right_pin_(GPIO_NUM_NC),
      remote_client_connected_(false),
      last_remote_client_connected_(false),
      rescue_enabled_(false),
      state_(State::Idle),
      state_started_at_us_(0)
{
}

void NavigationController::init()
{
#if CONFIG_ROBOT_RESCUE_NAVIGATION
    if (!valid_limit_pin(CONFIG_ROBOT_RESCUE_FRONT_LEFT_GPIO) ||
        !valid_limit_pin(CONFIG_ROBOT_RESCUE_FRONT_RIGHT_GPIO) ||
        CONFIG_ROBOT_RESCUE_FRONT_LEFT_GPIO == CONFIG_ROBOT_RESCUE_FRONT_RIGHT_GPIO) {
        ESP_LOGW(TAG, "Rescue navigation disabled: configure two distinct front limit GPIOs");
        return;
    }

    front_left_pin_ = static_cast<gpio_num_t>(CONFIG_ROBOT_RESCUE_FRONT_LEFT_GPIO);
    front_right_pin_ = static_cast<gpio_num_t>(CONFIG_ROBOT_RESCUE_FRONT_RIGHT_GPIO);

    gpio_config_t config{};
    config.pin_bit_mask = (1ULL << front_left_pin_) | (1ULL << front_right_pin_);
    config.mode = GPIO_MODE_INPUT;
#if CONFIG_ROBOT_RESCUE_LIMIT_ACTIVE_LOW
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
#else
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_ENABLE;
#endif
    config.intr_type = GPIO_INTR_DISABLE;

    const esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to initialize front limit GPIOs: %s",
                 esp_err_to_name(err));
        front_left_pin_ = GPIO_NUM_NC;
        front_right_pin_ = GPIO_NUM_NC;
        return;
    }

    rescue_enabled_ = true;
    ESP_LOGI(TAG, "Rescue navigation enabled");
#else
    ESP_LOGI(TAG, "Rescue navigation is disabled in Kconfig");
#endif
}

void NavigationController::set_remote_client_connected(bool connected)
{
    remote_client_connected_.store(connected, std::memory_order_relaxed);
}

void NavigationController::update()
{
    const bool remote_client_connected =
        remote_client_connected_.load(std::memory_order_relaxed);
    if (remote_client_connected != last_remote_client_connected_) {
        last_remote_client_connected_ = remote_client_connected;
        movements_.stop();
        state_ = State::Idle;
        state_started_at_us_ = esp_timer_get_time();
    }

    if (remote_client_connected) {
        return;
    }

    if (!rescue_enabled_) {
        if (state_ != State::Idle) {
            movements_.stop();
            state_ = State::Idle;
        }
        return;
    }

    switch (state_) {
    case State::Idle:
        start_advancing();
        break;
    case State::Advancing:
        if (has_front_obstacle()) {
            movements_.move_straight(RESCUE_SPEED, false);
            state_ = State::BackingUp;
            state_started_at_us_ = esp_timer_get_time();
        }
        break;
    case State::BackingUp:
        if (esp_timer_get_time() - state_started_at_us_ >=
            static_cast<int64_t>(BACKUP_DURATION_MS) * 1000) {
            start_random_rotation();
        }
        break;
    case State::Rotating:
        if (!movements_.is_rotation_active()) {
            start_advancing();
        } else if (esp_timer_get_time() - state_started_at_us_ >=
                   static_cast<int64_t>(ROTATION_TIMEOUT_MS) * 1000) {
            ESP_LOGE(TAG, "Rescue navigation stopped: turn timed out");
            movements_.stop();
            rescue_enabled_ = false;
            state_ = State::Idle;
        }
        break;
    }
}

bool NavigationController::has_front_obstacle() const
{
    return is_limit_active(front_left_pin_) || is_limit_active(front_right_pin_);
}

bool NavigationController::is_limit_active(gpio_num_t pin) const
{
    const int level = gpio_get_level(pin);
#if CONFIG_ROBOT_RESCUE_LIMIT_ACTIVE_LOW
    return level == 0;
#else
    return level != 0;
#endif
}

void NavigationController::start_advancing()
{
    movements_.move_straight(RESCUE_SPEED, true);
    state_ = State::Advancing;
    state_started_at_us_ = esp_timer_get_time();
}

void NavigationController::start_random_rotation()
{
    const uint32_t angle_range =
        static_cast<uint32_t>(MAX_TURN_ANGLE_DEGREES - MIN_TURN_ANGLE_DEGREES + 1);
    int16_t angle = static_cast<int16_t>(
        MIN_TURN_ANGLE_DEGREES + (esp_random() % angle_range));
    if ((esp_random() & 1U) != 0) {
        angle = -angle;
    }
    movements_.rotate(angle);
    state_ = State::Rotating;
    state_started_at_us_ = esp_timer_get_time();
}

}
