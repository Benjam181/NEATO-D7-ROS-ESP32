/* UART <-> TCP bridge for RPLidar C1 on ESP32

   This file is the ESP-IDF version of the transparent bridge expected by the
   ROS 2 / rplidar_ros driver. The logic is the same as the Arduino version,
   but the API is the ESP-IDF one. The Wi‑Fi and wiring constants are easy to
   change at the top of the file.
*/

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdbool.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "motor_control.h"
#include "BatteryTelemetry.h"

/* ---------------------------------------------------------------------------
 * User-editable configuration
 * --------------------------------------------------------------------------- */
// todo set these values in the Kconfig.projbuild file instead of hardcoding them here
#define WIFI_SSID          "Proximus-Home-991375"
#define WIFI_PASSWORD      "ynwpj3puexu5kmju"
#define TCP_SERVER_PORT    8888
#define LIDAR_UART_PORT    UART_NUM_1
#define LIDAR_UART_TX_PIN  GPIO_NUM_43   // adjust to your wiring
#define LIDAR_UART_RX_PIN  GPIO_NUM_44   // adjust to your wiring
#define LIDAR_UART_BAUD    460800
#define UART_RX_BUFFER_SZ  256
#define TCP_BUFFER_SZ      256

static const char *TAG = "lidar_bridge";

static bool s_wifi_connected = false;
static bool s_client_connected = false;
static int s_server_socket = -1;
static int s_client_socket = -1;

static void log_wifi_state(const char *message)
{
    ESP_LOGI(TAG, "%s", message);
}

static void close_client_socket(void)
{
    if (s_client_socket >= 0) {
        shutdown(s_client_socket, SHUT_RDWR);
        close(s_client_socket);
        s_client_socket = -1;
    }
    s_client_connected = false;
    ESP_LOGW(TAG, "TCP client disconnected. Waiting for a new connection.");
}

static void close_server_socket(void)
{
    if (s_server_socket >= 0) {
        shutdown(s_server_socket, SHUT_RDWR);
        close(s_server_socket);
        s_server_socket = -1;
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if (event_base != WIFI_EVENT) {
        return;
    }

    switch (event_id) {
        case WIFI_EVENT_STA_START:
            ESP_LOGI(TAG, "Starting Wi‑Fi STA.");
            esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_CONNECTED:
            s_wifi_connected = true;
            log_wifi_state("Wi‑Fi connected to the network.");
            break;

        case WIFI_EVENT_STA_DISCONNECTED:
            s_wifi_connected = false;
            ESP_LOGW(TAG, "Wi‑Fi disconnected. Automatic reconnection attempt.");
            esp_wifi_connect();
            break;

        default:
            break;
    }
}

static void ip_event_handler(void *arg, esp_event_base_t event_base,
                            int32_t event_id, void *event_data)
{
    if (event_base != IP_EVENT || event_id != IP_EVENT_STA_GOT_IP) {
        return;
    }

    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(TAG, "IP address obtained: " IPSTR, IP2STR(&event->ip_info.ip));
    s_wifi_connected = true;
}

void setupWifi(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wifi_init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                       ESP_EVENT_ANY_ID,
                                                       &wifi_event_handler,
                                                       NULL,
                                                       NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                       IP_EVENT_STA_GOT_IP,
                                                       &ip_event_handler,
                                                       NULL,
                                                       NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Wi‑Fi STA configuration complete. Waiting for connection...");
}

void setupUart(void)
{
    uart_config_t uart_config = {
        .baud_rate = LIDAR_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART_PORT, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART_PORT,
                                LIDAR_UART_TX_PIN,
                                LIDAR_UART_RX_PIN,
                                UART_PIN_NO_CHANGE,
                                UART_PIN_NO_CHANGE));

    const int uart_buffer_size = 2048;
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART_PORT,
                                       uart_buffer_size,
                                       uart_buffer_size,
                                       0,
                                       NULL,
                                       0));

    ESP_LOGI(TAG, "UART1 ready: RX=%d, TX=%d, %d baud, 8N1.",
             LIDAR_UART_RX_PIN, LIDAR_UART_TX_PIN, LIDAR_UART_BAUD);
}

void setupTcpServer(void)
{
    s_server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (s_server_socket < 0) {
        ESP_LOGE(TAG, "socket() failed: %s", strerror(errno));
        return;
    }

    int opt = 1;
    setsockopt(s_server_socket, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(TCP_SERVER_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };

    if (bind(s_server_socket, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "bind() failed on port %d: %s", TCP_SERVER_PORT, strerror(errno));
        close_server_socket();
        return;
    }

    if (listen(s_server_socket, 1) < 0) {
        ESP_LOGE(TAG, "listen() failed: %s", strerror(errno));
        close_server_socket();
        return;
    }

    int flags = fcntl(s_server_socket, F_GETFL, 0);
    fcntl(s_server_socket, F_SETFL, flags | O_NONBLOCK);

    ESP_LOGI(TAG, "TCP server ready on port %d. Waiting for a client...", TCP_SERVER_PORT);
}

static void accept_client_if_needed(void)
{
    if (s_client_socket >= 0) {
        return;
    }

    struct sockaddr_in client_addr;
    socklen_t client_addr_len = sizeof(client_addr);
    int new_socket = accept(s_server_socket, (struct sockaddr *)&client_addr, &client_addr_len);
    if (new_socket < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGE(TAG, "accept() failed: %s", strerror(errno));
        }
        return;
    }

    int flags = fcntl(new_socket, F_GETFL, 0);
    fcntl(new_socket, F_SETFL, flags | O_NONBLOCK);

    s_client_socket = new_socket;
    s_client_connected = true;

    ESP_LOGI(TAG, "TCP client connected from %s:%d", inet_ntoa(client_addr.sin_addr), ntohs(client_addr.sin_port));
}

static void relay_uart_to_tcp(void)
{
    if (!s_client_connected || s_client_socket < 0) {
        return;
    }

    uint8_t uart_rx_buffer[UART_RX_BUFFER_SZ];
    size_t buffered_len = 0;

    if (uart_get_buffered_data_len(LIDAR_UART_PORT, &buffered_len) != ESP_OK) {
        return;
    }

    if (buffered_len == 0) {
        return;
    }

    size_t bytes_to_read = buffered_len < sizeof(uart_rx_buffer) ? buffered_len : sizeof(uart_rx_buffer);
    int len = uart_read_bytes(LIDAR_UART_PORT, uart_rx_buffer, bytes_to_read, 0);
    if (len <= 0) {
        return;
    }

    int sent_total = 0;
    while (sent_total < len) {
        int sent_now = send(s_client_socket,
                            uart_rx_buffer + sent_total,
                            len - sent_total,
                            0);
        if (sent_now > 0) {
            sent_total += sent_now;
            continue;
        }

        if (sent_now < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        }

        // Disconnection or network error: close the connection cleanly.
        ESP_LOGW(TAG, "Unable to send to TCP client: %s", strerror(errno));
        close_client_socket();
        return;
    }
}

static void relay_tcp_to_uart(void)
{
    if (!s_client_connected || s_client_socket < 0) {
        return;
    }

    uint8_t tcp_buffer[TCP_BUFFER_SZ];
    int len = recv(s_client_socket, tcp_buffer, sizeof(tcp_buffer), 0);
    if (len > 0) {
        int written_total = 0;
        while (written_total < len) {
            int written_now = uart_write_bytes(LIDAR_UART_PORT,
                                              (const char *)tcp_buffer + written_total,
                                              len - written_total);
            if (written_now > 0) {
                written_total += written_now;
                continue;
            }

            if (written_now < 0) {
                ESP_LOGE(TAG, "UART write failed: %s", strerror(errno));
                return;
            }

            break;
        }
        printf("Relayed %d bytes from TCP to UART.\n", written_total);
        return;
    }

    if (len == 0) {
        close_client_socket();
        return;
    }

    if (errno != EAGAIN && errno != EWOULDBLOCK) {
        ESP_LOGW(TAG, "TCP receive error: %s", strerror(errno));
        close_client_socket();
    }
}

void handleBridge(void)
{
    if (s_server_socket < 0) {
        ESP_LOGW(TAG, "TCP server socket not ready yet. Waiting before retry.");
        vTaskDelay(pdMS_TO_TICKS(100));
        return;
    }

    if (!s_client_connected) {
        accept_client_if_needed();
    }

    if (s_client_connected) {
        relay_uart_to_tcp();
        relay_tcp_to_uart();
    }

    vTaskDelay(pdMS_TO_TICKS(1));
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    setupWifi();
    setupUart();
    setupTcpServer();

    esp_err_t motor_err = motor_control_start();
    if (motor_err != ESP_OK) {
        ESP_LOGE(TAG, "Motor control unavailable: %s", esp_err_to_name(motor_err));
    }

    esp_err_t battery_err = battery_telemetry_start();
    if (battery_err != ESP_OK) {
        ESP_LOGE(TAG, "Battery telemetry unavailable: %s", esp_err_to_name(battery_err));
    }

    ESP_LOGI(TAG, "Bridge ready. UART and TCP bytes flow in transparent mode.");

    while (true) {
        handleBridge(); 
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
