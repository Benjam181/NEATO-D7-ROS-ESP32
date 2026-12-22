#include "MotorCommandServer.h"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

namespace network {

namespace {
constexpr char TAG[] = "motor_command_server";
constexpr uint16_t MOTOR_CONTROL_PORT = 8889;
}

MotorCommandServer::MotorCommandServer(motor::DriveController &drive_controller)
    : TcpServer(TAG, MOTOR_CONTROL_PORT, 6144),
      drive_controller_(drive_controller)
{
}

void MotorCommandServer::on_client_connected(int)
{
    drive_controller_.set_remote_client_connected(true);
    drive_controller_.stop();
}

void MotorCommandServer::on_client_disconnected(int)
{
    drive_controller_.set_remote_client_connected(false);
}

void MotorCommandServer::handle_client(int client_socket)
{
    char line[96];
    size_t line_length = 0;
    char buffer[64];

    while (true) {
        const ssize_t received = recv(client_socket, buffer, sizeof(buffer), 0);
        if (received == 0) {
            return;
        }
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            ESP_LOGW(TAG, "Motor client receive failed: %s", std::strerror(errno));
            return;
        }

        for (ssize_t i = 0; i < received; ++i) {
            const char character = buffer[i];
            if (character == '\n') {
                if (line_length > 0 && line[line_length - 1] == '\r') {
                    --line_length;
                }
                line[line_length] = '\0';
                if (!handle_command(client_socket, line)) {
                    return;
                }
                line_length = 0;
            } else if (line_length < sizeof(line) - 1) {
                line[line_length++] = character;
            } else {
                constexpr char response[] = "ERR command too long\n";
                send_all(client_socket, response, sizeof(response) - 1);
                return;
            }
        }
    }
}

bool MotorCommandServer::handle_command(int client_socket, const char *line)
{
    if (std::strcmp(line, "STOP") == 0) {
        drive_controller_.stop();
        constexpr char response[] = "OK STOP\n";
        return send_all(client_socket, response, sizeof(response) - 1);
    }

    int speed = 0;
    char direction[12]{};
    int consumed = 0;
    if (std::sscanf(line, "MOVE %d %11s %n", &speed, direction, &consumed) == 2 &&
        consumed > 0) {
        if (speed < 0 || speed > 255) {
            ESP_LOGE(TAG, "Requested speed %d is outside the allowed range 0-255",
                     speed);
        } else {
            const char *trailing = line + consumed;
            while (*trailing == ' ' || *trailing == '\t' || *trailing == '\r') {
                ++trailing;
            }
            if (*trailing == '\0' &&
                (std::strcmp(direction, "FORWARD") == 0 ||
                 std::strcmp(direction, "REVERSE") == 0)) {
                drive_controller_.move_straight(
                    static_cast<uint8_t>(speed),
                    std::strcmp(direction, "FORWARD") == 0);
                constexpr char response[] = "OK MOVE\n";
                return send_all(client_socket, response, sizeof(response) - 1);
            }
        }
    }

    int degrees = 0;
    consumed = 0;
    if (std::sscanf(line, "ROTATE %d %n", &degrees, &consumed) == 1 &&
        consumed > 0) {
        if (degrees < -360 || degrees > 360) {
            ESP_LOGE(TAG,
                     "Requested rotation %d degrees is outside the allowed range -360..360",
                     degrees);
        } else {
            const char *trailing = line + consumed;
            while (*trailing == ' ' || *trailing == '\t' || *trailing == '\r') {
                ++trailing;
            }
            if (*trailing == '\0') {
                drive_controller_.rotate(static_cast<int16_t>(degrees));
                constexpr char response[] = "OK ROTATE\n";
                return send_all(client_socket, response, sizeof(response) - 1);
            }
        }
    }

    constexpr char response[] =
        "ERR Use MOVE <0-255> <FORWARD|REVERSE>, ROTATE <-360..360>, or STOP\n";
    send_all(client_socket, response, sizeof(response) - 1);
    return false;
}

}
