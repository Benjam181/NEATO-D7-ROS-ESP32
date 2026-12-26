#include "EncoderTelemetryServer.h"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "lwip/sockets.h"

namespace network {

namespace {
constexpr char TAG[] = "encoder_telemetry_server";
constexpr uint16_t ENCODER_DATA_PORT = 8890;
constexpr uint32_t ENCODER_DATA_PERIOD_MS = 100;
}

EncoderTelemetryServer::EncoderTelemetryServer(motor::DriveController &drive_controller)
    : TcpServer(TAG, ENCODER_DATA_PORT, 6144),
      drive_controller_(drive_controller)
{
}

void EncoderTelemetryServer::handle_client(int client_socket)
{
    timeval receive_timeout{
        .tv_sec = 0,
        .tv_usec = static_cast<suseconds_t>(ENCODER_DATA_PERIOD_MS * 1000),
    };
    if (setsockopt(client_socket, SOL_SOCKET, SO_RCVTIMEO,
                   &receive_timeout, sizeof(receive_timeout)) < 0) {
        ESP_LOGW(TAG, "Unable to set receive timeout: %s", std::strerror(errno));
    }

    char receive_buffer[32];
    while (true) {
        const ssize_t received = recv(client_socket, receive_buffer,
                                      sizeof(receive_buffer), 0);
        if (received == 0) {
            return;
        }
        if (received < 0 && errno != EINTR &&
            errno != EAGAIN && errno != EWOULDBLOCK) {
            ESP_LOGW(TAG, "Encoder client receive failed: %s", std::strerror(errno));
            return;
        }

        const motor::EncoderTelemetry telemetry = drive_controller_.get_telemetry();
        char response[160];
        const int length = std::snprintf(
            response, sizeof(response),
            "{\"left_pulses\":%lu,\"left_speed\":%u,"
            "\"right_pulses\":%lu,\"right_speed\":%u}\n",
            static_cast<unsigned long>(telemetry.left_pulses),
            static_cast<unsigned>(telemetry.left_speed),
            static_cast<unsigned long>(telemetry.right_pulses),
            static_cast<unsigned>(telemetry.right_speed));
        if (length <= 0 || length >= static_cast<int>(sizeof(response))) {
            ESP_LOGW(TAG, "Unable to format encoder telemetry");
            return;
        }
        if (!send_all(client_socket, response, static_cast<size_t>(length))) {
            ESP_LOGW(TAG, "Unable to send encoder telemetry: %s",
                     std::strerror(errno));
            return;
        }

    }
}

}
