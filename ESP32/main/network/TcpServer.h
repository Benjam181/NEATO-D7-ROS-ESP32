#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_err.h"

namespace network {

class TcpServer {
public:
    TcpServer(const char *name, uint16_t port, uint32_t stack_size);
    virtual ~TcpServer() = default;

    esp_err_t start();

protected:
    virtual void handle_client(int client_socket) = 0;
    virtual void on_client_connected(int client_socket);
    virtual void on_client_disconnected(int client_socket);

    static bool send_all(int socket, const char *data, size_t length);

private:
    static void task_entry(void *arg);
    void run();

    const char *name_;
    uint16_t port_;
    uint32_t stack_size_;
};

}
