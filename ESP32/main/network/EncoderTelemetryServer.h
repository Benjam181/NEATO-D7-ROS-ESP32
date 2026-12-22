#pragma once

#include "TcpServer.h"
#include "robot/DriveController.h"

namespace network {

class EncoderTelemetryServer : public TcpServer {
public:
    explicit EncoderTelemetryServer(motor::DriveController &drive_controller);

protected:
    void handle_client(int client_socket) override;

private:
    motor::DriveController &drive_controller_;
};

}
