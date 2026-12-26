#include "TcpServer.h"

#include <cerrno>
#include <cstring>
#include <unistd.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

namespace network {

TcpServer::TcpServer(const char *name, uint16_t port, uint32_t stack_size)
    : name_(name),
      port_(port),
      stack_size_(stack_size)
{
}

esp_err_t TcpServer::start()
{
    if (xTaskCreate(task_entry, name_, stack_size_, this, 5, nullptr) != pdPASS) {
        ESP_LOGE(name_, "Unable to start server task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void TcpServer::on_client_connected(int)
{
}

void TcpServer::on_client_disconnected(int)
{
}

bool TcpServer::send_all(int socket, const char *data, size_t length)
{
    size_t sent = 0;
    while (sent < length) {
        const ssize_t result = send(socket, data + sent, length - sent, 0);
        if (result < 0 && errno == EINTR) {
            continue;
        }
        if (result <= 0) {
            ESP_LOGW("tcp_server", "TCP send failed: %s",
                     result < 0 ? std::strerror(errno) : "socket closed");
            return false;
        }
        sent += static_cast<size_t>(result);
    }
    return true;
}

void TcpServer::task_entry(void *arg)
{
    static_cast<TcpServer *>(arg)->run();
}

void TcpServer::run()
{
    const int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server_socket < 0) {
        ESP_LOGE(name_, "Unable to create TCP socket: %s", std::strerror(errno));
        vTaskDelete(nullptr);
        return;
    }

    int reuse_address = 1;
    if (setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR,
                   &reuse_address, sizeof(reuse_address)) < 0) {
        ESP_LOGW(name_, "Unable to set SO_REUSEADDR: %s", std::strerror(errno));
    }

    sockaddr_in server_address{};
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(port_);
    server_address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(server_socket, reinterpret_cast<sockaddr *>(&server_address),
             sizeof(server_address)) < 0 ||
        listen(server_socket, 1) < 0) {
        ESP_LOGE(name_, "Unable to listen on TCP port %u: %s",
                 static_cast<unsigned>(port_), std::strerror(errno));
        close(server_socket);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(name_, "TCP server listening on port %u",
             static_cast<unsigned>(port_));

    while (true) {
        sockaddr_in client_address{};
        socklen_t address_length = sizeof(client_address);
        const int client_socket = accept(
            server_socket, reinterpret_cast<sockaddr *>(&client_address),
            &address_length);
        if (client_socket < 0) {
            ESP_LOGW(name_, "TCP accept failed: %s", std::strerror(errno));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        ESP_LOGI(name_, "Client connected from %s",
                 inet_ntoa(client_address.sin_addr));
        on_client_connected(client_socket);
        handle_client(client_socket);
        on_client_disconnected(client_socket);
        shutdown(client_socket, SHUT_RDWR);
        close(client_socket);
        ESP_LOGI(name_, "Client disconnected");
    }
}

}
