#pragma once

#include "TcpServer.h"

namespace network {

class ErrorLogServer : public TcpServer {
public:
    ErrorLogServer();

    esp_err_t initialize();
    esp_err_t start();

protected:
    void handle_client(int client_socket) override;
};

}
