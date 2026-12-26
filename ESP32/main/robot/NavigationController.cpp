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
      rescue_enabled_(false)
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
    RescueNavigationInput input{};
    input.remote_client_connected =
        remote_client_connected_.load(std::memory_order_relaxed);
    input.rescue_enabled = rescue_enabled_;
    input.obstacle_detected =
        rescue_enabled_ && !input.remote_client_connected && has_front_obstacle();
    input.rotation_active =
        !input.remote_client_connected && movements_.is_rotation_active();
    input.now_ms = static_cast<uint64_t>(esp_timer_get_time() / 1000);

    const RescueNavigationStep step = rescue_logic_.update(input);
    if (step.stop) {
        movements_.stop();
    }
    if (step.disable_rescue) {
        ESP_LOGE(TAG, "Rescue navigation stopped: turn timed out");
        rescue_enabled_ = false;
    }

    switch (step.motion) {
    case RescueMotion::None:
        break;
    case RescueMotion::Advance:
        movements_.move_straight(RESCUE_SPEED, true);
        break;
    case RescueMotion::Reverse:
        movements_.move_straight(RESCUE_SPEED, false);
        break;
    case RescueMotion::BeginRotation:
        movements_.rotate(random_turn_angle());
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

int16_t NavigationController::random_turn_angle() const
{
    const uint32_t angle_range =
        static_cast<uint32_t>(MAX_TURN_ANGLE_DEGREES - MIN_TURN_ANGLE_DEGREES + 1);
    int16_t angle = static_cast<int16_t>(
        MIN_TURN_ANGLE_DEGREES + (esp_random() % angle_range));
    if ((esp_random() & 1U) != 0) {
        angle = -angle;
    }
    return angle;
}

}
