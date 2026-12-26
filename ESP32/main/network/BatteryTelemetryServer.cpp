#include "BatteryTelemetryServer.h"

#include <cerrno>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace network {

namespace {
constexpr char TAG[] = "battery_telemetry_server";
constexpr uint16_t BATTERY_DATA_PORT = 8891;
constexpr uint32_t BATTERY_DATA_PERIOD_MS = 5000;
}

BatteryTelemetryServer::BatteryTelemetryServer(robot::BatteryService &battery_service)
    : TcpServer(TAG, BATTERY_DATA_PORT, 6144),
      battery_service_(battery_service)
{
}

void BatteryTelemetryServer::handle_client(int client_socket)
{
    while (true) {
        char telemetry[256];
        if (!battery_service_.format_telemetry(telemetry, sizeof(telemetry))) {
            return;
        }
        if (!send_all(client_socket, telemetry, std::strlen(telemetry))) {
            ESP_LOGW(TAG, "Unable to send battery telemetry: %s", std::strerror(errno));
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(BATTERY_DATA_PERIOD_MS));
    }
}

}
