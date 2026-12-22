#include "RobotServices.h"

#include "esp_log.h"
#include "network/BatteryTelemetryServer.h"
#include "network/EncoderTelemetryServer.h"
#include "network/ErrorLogServer.h"
#include "network/LidarTcpServer.h"
#include "network/MotorCommandServer.h"
#include "robot/BatteryService.h"
#include "robot/DriveController.h"

namespace {
constexpr char TAG[] = "robot_services";

motor::DriveController drive_controller;
robot::BatteryService battery_service;
network::LidarTcpServer lidar_server;
network::MotorCommandServer motor_server(drive_controller);
network::EncoderTelemetryServer encoder_server(drive_controller);
network::BatteryTelemetryServer battery_server(battery_service);
network::ErrorLogServer error_log_server;

void record_start_result(const char *service, esp_err_t err, esp_err_t &first_error)
{
    if (err == ESP_OK) {
        return;
    }
    ESP_LOGE(TAG, "Unable to start %s: %s", service, esp_err_to_name(err));
    if (first_error == ESP_OK) {
        first_error = err;
    }
}
}

extern "C" esp_err_t robot_error_logging_initialize(void)
{
    return error_log_server.initialize();
}

extern "C" esp_err_t robot_services_start(void)
{
    esp_err_t first_error = ESP_OK;
    record_start_result("error log server", error_log_server.start(), first_error);

    const esp_err_t drive_error = drive_controller.start();
    record_start_result("drive controller", drive_error, first_error);

    const esp_err_t battery_error = battery_service.init();
    record_start_result("battery service", battery_error, first_error);

    record_start_result("LiDAR server", lidar_server.start(), first_error);
    if (drive_error == ESP_OK) {
        record_start_result("motor command server", motor_server.start(), first_error);
        record_start_result("encoder telemetry server", encoder_server.start(), first_error);
    }
    if (battery_error == ESP_OK) {
        record_start_result("battery telemetry server", battery_server.start(), first_error);
    }
    return first_error;
}
