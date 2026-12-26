#pragma once

#include "TcpServer.h"

namespace network {

class LidarTcpServer : public TcpServer {
public:
    LidarTcpServer();

protected:
    void handle_client(int client_socket) override;
};

}
