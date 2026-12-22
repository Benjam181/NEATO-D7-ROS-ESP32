#pragma once

#include "TcpServer.h"
#include "robot/BatteryService.h"

namespace network {

class BatteryTelemetryServer : public TcpServer {
public:
    explicit BatteryTelemetryServer(robot::BatteryService &battery_service);

protected:
    void handle_client(int client_socket) override;

private:
    robot::BatteryService &battery_service_;
};

}
