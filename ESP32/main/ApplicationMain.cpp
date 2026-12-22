#include <cstdio>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "RobotServices.h"

namespace {
#ifdef CONFIG_ESP_WIFI_SSID
constexpr char WIFI_SSID[] = CONFIG_ESP_WIFI_SSID;
#else
constexpr char WIFI_SSID[] = "";
#endif

#ifdef CONFIG_ESP_WIFI_PASSWORD
constexpr char WIFI_PASSWORD[] = CONFIG_ESP_WIFI_PASSWORD;
#else
constexpr char WIFI_PASSWORD[] = "";
#endif

constexpr char TAG[] = "robot_firmware";
constexpr uart_port_t LIDAR_UART_PORT = UART_NUM_1;
constexpr gpio_num_t LIDAR_UART_TX_PIN = GPIO_NUM_43;
constexpr gpio_num_t LIDAR_UART_RX_PIN = GPIO_NUM_44;
constexpr int LIDAR_UART_BAUD = 460800;

void wifi_event_handler(void *, esp_event_base_t event_base,
                        int32_t event_id, void *)
{
    if (event_base != WIFI_EVENT) {
        return;
    }

    switch (event_id) {
    case WIFI_EVENT_STA_START:
        ESP_LOGI(TAG, "Starting Wi-Fi station");
        ESP_ERROR_CHECK(esp_wifi_connect());
        break;
    case WIFI_EVENT_STA_CONNECTED:
        ESP_LOGI(TAG, "Connected to Wi-Fi");
        break;
    case WIFI_EVENT_STA_DISCONNECTED:
        ESP_LOGW(TAG, "Wi-Fi disconnected; reconnecting");
        ESP_ERROR_CHECK(esp_wifi_connect());
        break;
    default:
        break;
    }
}

void ip_event_handler(void *, esp_event_base_t event_base,
                      int32_t event_id, void *event_data)
{
    if (event_base != IP_EVENT || event_id != IP_EVENT_STA_GOT_IP) {
        return;
    }

    const auto *event = static_cast<ip_event_got_ip_t *>(event_data);
    ESP_LOGI(TAG, "Got IP address: " IPSTR, IP2STR(&event->ip_info.ip));
}

void setup_wifi()
{
    if (WIFI_SSID[0] == '\0') {
        ESP_LOGE(TAG, "Wi-Fi SSID is not configured; Wi-Fi will not start");
        return;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wifi_init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_init_config));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, nullptr, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, ip_event_handler, nullptr, nullptr));

    wifi_config_t wifi_config{};
    std::snprintf(reinterpret_cast<char *>(wifi_config.sta.ssid),
                  sizeof(wifi_config.sta.ssid), "%s", WIFI_SSID);
    std::snprintf(reinterpret_cast<char *>(wifi_config.sta.password),
                  sizeof(wifi_config.sta.password), "%s", WIFI_PASSWORD);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Wi-Fi station started");
}

void setup_lidar_uart()
{
    uart_config_t uart_config{};
    uart_config.baud_rate = LIDAR_UART_BAUD;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart_config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART_PORT, LIDAR_UART_TX_PIN,
                                 LIDAR_UART_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    constexpr int UART_BUFFER_SIZE = 2048;
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART_PORT, UART_BUFFER_SIZE,
                                        UART_BUFFER_SIZE, 0, nullptr, 0));
    ESP_LOGI(TAG, "LiDAR UART ready on GPIO %d/%d at %d baud",
             LIDAR_UART_RX_PIN, LIDAR_UART_TX_PIN, LIDAR_UART_BAUD);
}
}

extern "C" void app_main(void)
{
    esp_err_t err = robot_error_logging_initialize();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to initialize error log buffering: %s",
                 esp_err_to_name(err));
    }

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    setup_wifi();
    setup_lidar_uart();

    err = robot_services_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "One or more robot services failed to start: %s",
                 esp_err_to_name(err));
    }

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
