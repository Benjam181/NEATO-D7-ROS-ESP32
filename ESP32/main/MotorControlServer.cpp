#include "motor_control.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cinttypes>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "Encoder.h"
#include "Movements.h"
#include "PID.h"
#include "Wheel.h"

namespace {
constexpr char TAG[] = "motor_control";
constexpr uint16_t MOTOR_CONTROL_PORT = 8889;
constexpr uint16_t ENCODER_DATA_PORT = 8890;
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr uint32_t ENCODER_DATA_PERIOD_MS = 100;

Encoder left_encoder(GPIO_NUM_47);
Encoder right_encoder(GPIO_NUM_1);
PID left_pid(2.0f, 10.0f, 0.0f, 0.01f, 0.0f, 255.0f);
PID right_pid(2.0f, 10.0f, 0.0f, 0.01f, 0.0f, 255.0f);
Wheel left_wheel(GPIO_NUM_4, GPIO_NUM_5, LEDC_CHANNEL_0, LEDC_CHANNEL_1,
                 left_encoder, left_pid);
Wheel right_wheel(GPIO_NUM_8, GPIO_NUM_18, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
                  right_encoder, right_pid);
Movements movements(left_wheel, right_wheel);
SemaphoreHandle_t movements_mutex = nullptr;

bool has_only_trailing_whitespace(const char *text)
{
    while (*text != '\0') {
        if (*text != ' ' && *text != '\t' && *text != '\r') {
            return false;
        }
        ++text;
    }
    return true;
}

void send_response(int client_socket, const char *response)
{
    size_t sent = 0;
    const size_t response_length = std::strlen(response);
    while (sent < response_length) {
        const ssize_t result = send(client_socket, response + sent,
                                    response_length - sent, 0);
        if (result < 0 && errno == EINTR) {
            continue;
        }
        if (result <= 0) {
            ESP_LOGW(TAG, "Motor TCP response send failed: %s",
                     result < 0 ? std::strerror(errno) : "socket closed");
            return;
        }
        sent += static_cast<size_t>(result);
    }
}

bool handle_command(int client_socket, const char *line)
{
    if (std::strcmp(line, "STOP") == 0) {
        xSemaphoreTake(movements_mutex, portMAX_DELAY);
        movements.stop();
        xSemaphoreGive(movements_mutex);
        send_response(client_socket, "OK STOP\n");
        return true;
    }

    int speed = 0;
    char direction[12]{};
    int consumed = 0;
    if (std::sscanf(line, "MOVE %d %11s %n", &speed, direction, &consumed) == 2 &&
        consumed > 0 && has_only_trailing_whitespace(line + consumed) &&
        speed >= 0 && speed <= 255 &&
        (std::strcmp(direction, "FORWARD") == 0 ||
         std::strcmp(direction, "REVERSE") == 0)) {
        xSemaphoreTake(movements_mutex, portMAX_DELAY);
        movements.move_straight(static_cast<uint8_t>(speed),
                                std::strcmp(direction, "FORWARD") == 0);
        xSemaphoreGive(movements_mutex);
        send_response(client_socket, "OK MOVE\n");
        return true;
    }

    int degrees = 0;
    consumed = 0;
    if (std::sscanf(line, "ROTATE %d %n", &degrees, &consumed) == 1 &&
        consumed > 0 && has_only_trailing_whitespace(line + consumed) &&
        degrees >= -360 && degrees <= 360) {
        xSemaphoreTake(movements_mutex, portMAX_DELAY);
        movements.rotate(static_cast<int16_t>(degrees));
        xSemaphoreGive(movements_mutex);
        send_response(client_socket, "OK ROTATE\n");
        return true;
    }

    send_response(client_socket,
                  "ERR Use MOVE <0-255> <FORWARD|REVERSE>, ROTATE <-360..360>, or STOP\n");
    return false;
}

void control_task(void *)
{
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        if (xSemaphoreTake(movements_mutex, portMAX_DELAY) == pdTRUE) {
            movements.update_control_loop();
            xSemaphoreGive(movements_mutex);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

void client_task(int client_socket)
{
    char line[96];
    size_t line_length = 0;
    char buffer[64];

    while (true) {
        const ssize_t received = recv(client_socket, buffer, sizeof(buffer), 0);
        if (received == 0) {
            break;
        }
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            ESP_LOGW(TAG, "Motor client receive failed: %s", std::strerror(errno));
            break;
        }

        bool close_connection = false;
        for (ssize_t i = 0; i < received; ++i) {
            const char character = buffer[i];
            if (character == '\n') {
                if (line_length > 0 && line[line_length - 1] == '\r') {
                    --line_length;
                }
                line[line_length] = '\0';
                if (!handle_command(client_socket, line)) {
                    close_connection = true;
                    break;
                }
                line_length = 0;
            } else if (line_length < sizeof(line) - 1) {
                line[line_length++] = character;
            } else {
                send_response(client_socket, "ERR command too long\n");
                close_connection = true;
                break;
            }
        }
        if (close_connection) {
            break;
        }
    }

    xSemaphoreTake(movements_mutex, portMAX_DELAY);
    movements.stop();
    xSemaphoreGive(movements_mutex);
    shutdown(client_socket, SHUT_RDWR);
    close(client_socket);
}

void encoder_client_task(int client_socket)
{
    timeval receive_timeout{
        .tv_sec = 0,
        .tv_usec = static_cast<suseconds_t>(ENCODER_DATA_PERIOD_MS * 1000),
    };
    if (setsockopt(client_socket, SOL_SOCKET, SO_RCVTIMEO,
                   &receive_timeout, sizeof(receive_timeout)) < 0) {
        ESP_LOGW(TAG, "Unable to set encoder TCP receive timeout: %s",
                 std::strerror(errno));
    }

    char receive_buffer[32];
    while (true) {
        const ssize_t received = recv(client_socket, receive_buffer,
                                      sizeof(receive_buffer), 0);
        if (received == 0) {
            break;
        }
        if (received < 0 && errno != EINTR &&
            errno != EAGAIN && errno != EWOULDBLOCK) {
            break;
        }

        char telemetry[160];
        const int telemetry_length = std::snprintf(
            telemetry, sizeof(telemetry),
            "{\"left_pulses\":%" PRIu32 ",\"left_speed\":%u,"
            "\"right_pulses\":%" PRIu32 ",\"right_speed\":%u}\n",
            left_wheel.get_pulse_count(),
            static_cast<unsigned>(left_wheel.get_measured_speed()),
            right_wheel.get_pulse_count(),
            static_cast<unsigned>(right_wheel.get_measured_speed()));
        if (telemetry_length <= 0 ||
            telemetry_length >= static_cast<int>(sizeof(telemetry))) {
            ESP_LOGW(TAG, "Unable to format encoder telemetry");
            break;
        }
        send_response(client_socket, telemetry);
    }

    shutdown(client_socket, SHUT_RDWR);
    close(client_socket);
}

void server_task(void *)
{
    const int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server_socket < 0) {
        ESP_LOGE(TAG, "Unable to create motor TCP socket: %s", std::strerror(errno));
        vTaskDelete(nullptr);
        return;
    }

    int reuse_address = 1;
    if (setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR,
                   &reuse_address, sizeof(reuse_address)) < 0) {
        ESP_LOGW(TAG, "Unable to set SO_REUSEADDR: %s", std::strerror(errno));
    }

    sockaddr_in server_address{};
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(MOTOR_CONTROL_PORT);
    server_address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(server_socket, reinterpret_cast<sockaddr *>(&server_address),
             sizeof(server_address)) < 0 ||
        listen(server_socket, 1) < 0) {
        ESP_LOGE(TAG, "Unable to listen on motor TCP port %u: %s",
                 static_cast<unsigned>(MOTOR_CONTROL_PORT), std::strerror(errno));
        close(server_socket);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Motor command server listening on TCP port %u",
             static_cast<unsigned>(MOTOR_CONTROL_PORT));

    while (true) {
        sockaddr_in client_address{};
        socklen_t address_length = sizeof(client_address);
        const int client_socket = accept(server_socket,
                                          reinterpret_cast<sockaddr *>(&client_address),
                                          &address_length);
        if (client_socket < 0) {
            ESP_LOGW(TAG, "Motor TCP accept failed: %s", std::strerror(errno));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        ESP_LOGI(TAG, "Motor client connected from %s",
                 inet_ntoa(client_address.sin_addr));
        client_task(client_socket);
        ESP_LOGI(TAG, "Motor client disconnected; motors stopped");
    }
}

void encoder_server_task(void *)
{
    const int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server_socket < 0) {
        ESP_LOGE(TAG, "Unable to create encoder TCP socket: %s", std::strerror(errno));
        vTaskDelete(nullptr);
        return;
    }

    int reuse_address = 1;
    if (setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR,
                   &reuse_address, sizeof(reuse_address)) < 0) {
        ESP_LOGW(TAG, "Unable to set encoder SO_REUSEADDR: %s",
                 std::strerror(errno));
    }

    sockaddr_in server_address{};
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(ENCODER_DATA_PORT);
    server_address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(server_socket, reinterpret_cast<sockaddr *>(&server_address),
             sizeof(server_address)) < 0 ||
        listen(server_socket, 1) < 0) {
        ESP_LOGE(TAG, "Unable to listen on encoder TCP port %u: %s",
                 static_cast<unsigned>(ENCODER_DATA_PORT), std::strerror(errno));
        close(server_socket);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Encoder telemetry server listening on TCP port %u",
             static_cast<unsigned>(ENCODER_DATA_PORT));

    while (true) {
        sockaddr_in client_address{};
        socklen_t address_length = sizeof(client_address);
        const int client_socket = accept(server_socket,
                                          reinterpret_cast<sockaddr *>(&client_address),
                                          &address_length);
        if (client_socket < 0) {
            ESP_LOGW(TAG, "Encoder TCP accept failed: %s", std::strerror(errno));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        ESP_LOGI(TAG, "Encoder telemetry client connected from %s",
                 inet_ntoa(client_address.sin_addr));
        encoder_client_task(client_socket);
        ESP_LOGI(TAG, "Encoder telemetry client disconnected");
    }
}
}

extern "C" esp_err_t motor_control_start(void)
{
    ledc_timer_config_t timer_config{};
    timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_config.duty_resolution = LEDC_TIMER_8_BIT;
    timer_config.timer_num = LEDC_TIMER_0;
    timer_config.freq_hz = 1000;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK) {
        return err;
    }
    err = left_encoder.init();
    if (err != ESP_OK) {
        return err;
    }
    err = right_encoder.init();
    if (err != ESP_OK) {
        return err;
    }
    err = left_wheel.init();
    if (err != ESP_OK) {
        return err;
    }
    err = right_wheel.init();
    if (err != ESP_OK) {
        return err;
    }

    movements_mutex = xSemaphoreCreateMutex();
    if (movements_mutex == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(control_task, "motor_control", 4096, nullptr, 5, nullptr) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(server_task, "motor_server", 6144, nullptr, 5, nullptr) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(encoder_server_task, "encoder_server", 6144, nullptr, 5, nullptr) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
