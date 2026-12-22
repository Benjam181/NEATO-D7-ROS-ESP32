#include "MotorCommandServer.h"

#include <cerrno>
#include <cstring>

#include "MotorCommandParser.h"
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
    const MotorCommandParseResult result = parse_motor_command(line);
    if (!result) {
        if (result.error == MotorCommandParseError::SpeedOutOfRange) {
            ESP_LOGE(TAG,
                     "Requested speed %lld is outside the allowed range 0-255",
                     static_cast<long long>(result.requested_value));
        } else if (result.error == MotorCommandParseError::RotationOutOfRange) {
            ESP_LOGE(TAG,
                     "Requested rotation %lld degrees is outside the allowed range -360..360",
                     static_cast<long long>(result.requested_value));
        }

        constexpr char response[] =
            "ERR Use MOVE <0-255> <FORWARD|REVERSE>, ROTATE <-360..360>, or STOP\n";
        send_all(client_socket, response, sizeof(response) - 1);
        return false;
    }

    switch (result.command.type) {
    case MotorCommandType::Stop: {
        drive_controller_.stop();
        constexpr char response[] = "OK STOP\n";
        return send_all(client_socket, response, sizeof(response) - 1);
    }
    case MotorCommandType::Move: {
        drive_controller_.move_straight(result.command.speed,
                                        result.command.forward);
        constexpr char response[] = "OK MOVE\n";
        return send_all(client_socket, response, sizeof(response) - 1);
    }
    case MotorCommandType::Rotate: {
        drive_controller_.rotate(result.command.degrees);
        constexpr char response[] = "OK ROTATE\n";
        return send_all(client_socket, response, sizeof(response) - 1);
    }
    }
    return false;
}

}
