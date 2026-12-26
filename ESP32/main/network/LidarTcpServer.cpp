#include "LidarTcpServer.h"

#include <cerrno>
#include <cstring>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

namespace network {

namespace {
constexpr char TAG[] = "lidar_tcp_server";
constexpr uint16_t LIDAR_DATA_PORT = 8888;
constexpr uart_port_t LIDAR_UART_PORT = UART_NUM_1;
constexpr size_t BUFFER_SIZE = 256;
}

LidarTcpServer::LidarTcpServer()
    : TcpServer(TAG, LIDAR_DATA_PORT, 6144)
{
}

void LidarTcpServer::handle_client(int client_socket)
{
    timeval receive_timeout{
        .tv_sec = 0,
        .tv_usec = 10000,
    };
    if (setsockopt(client_socket, SOL_SOCKET, SO_RCVTIMEO,
                   &receive_timeout, sizeof(receive_timeout)) < 0) {
        ESP_LOGW(TAG, "Unable to set receive timeout: %s", std::strerror(errno));
    }

    uint8_t buffer[BUFFER_SIZE];
    while (true) {
        size_t buffered_length = 0;
        if (uart_get_buffered_data_len(LIDAR_UART_PORT, &buffered_length) == ESP_OK &&
            buffered_length > 0) {
            const size_t bytes_to_read =
                buffered_length < sizeof(buffer) ? buffered_length : sizeof(buffer);
            const int bytes_read = uart_read_bytes(
                LIDAR_UART_PORT, buffer, bytes_to_read, 0);
            if (bytes_read > 0 &&
                !send_all(client_socket, reinterpret_cast<const char *>(buffer),
                          static_cast<size_t>(bytes_read))) {
                ESP_LOGW(TAG, "Unable to send LiDAR data: %s", std::strerror(errno));
                return;
            }
        }

        const ssize_t received = recv(client_socket, buffer, sizeof(buffer), 0);
        if (received == 0) {
            return;
        }
        if (received < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            ESP_LOGW(TAG, "LiDAR client receive failed: %s", std::strerror(errno));
            return;
        }

        size_t written = 0;
        while (written < static_cast<size_t>(received)) {
            const int bytes_written = uart_write_bytes(
                LIDAR_UART_PORT,
                reinterpret_cast<const char *>(buffer) + written,
                static_cast<size_t>(received) - written);
            if (bytes_written <= 0) {
                ESP_LOGE(TAG, "Unable to write LiDAR command to UART");
                return;
            }
            written += static_cast<size_t>(bytes_written);
        }
    }

    }
}
