#pragma once

#include "TcpServer.h"
#include "robot/DriveController.h"

namespace network {

class MotorCommandServer : public TcpServer {
public:
    explicit MotorCommandServer(motor::DriveController &drive_controller);

protected:
    void handle_client(int client_socket) override;
    void on_client_connected(int client_socket) override;
    void on_client_disconnected(int client_socket) override;

private:
    bool handle_command(int client_socket, const char *line);

    motor::DriveController &drive_controller_;
};

}
