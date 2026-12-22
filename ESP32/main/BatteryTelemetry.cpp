#include "BatteryTelemetry.h"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

namespace {
constexpr char TAG[] = "battery_telemetry";
constexpr uint16_t BATTERY_DATA_PORT = 8891;
constexpr uint32_t BATTERY_DATA_PERIOD_MS = 5000;
constexpr uint8_t BATTERY_I2C_ADDRESS = 0x0B;
constexpr uint32_t BATTERY_I2C_SPEED_HZ = 10000;

i2c_master_bus_handle_t battery_bus = nullptr;
i2c_master_dev_handle_t battery_device = nullptr;

struct BatteryReading {
    bool temperature_valid;
    uint16_t temperature_deci_kelvin;
    bool voltage_valid;
    uint16_t voltage_mv;
    bool charge_valid;
    uint16_t charge_percent;
    bool cell_valid[4];
    uint16_t cell_mv[4];
};

bool read_word(uint8_t command, uint16_t &value)
{
    uint8_t response[2];
    const esp_err_t err = i2c_master_transmit_receive(
        battery_device, &command, sizeof(command), response, sizeof(response), 100);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SMBus command 0x%02X failed: %s",
                 command, esp_err_to_name(err));
        return false;
    }

    value = static_cast<uint16_t>(response[0]) |
            (static_cast<uint16_t>(response[1]) << 8);
    return true;
}

BatteryReading read_battery()
{
    BatteryReading reading{};
    reading.temperature_valid = read_word(0x08, reading.temperature_deci_kelvin);
    reading.voltage_valid = read_word(0x09, reading.voltage_mv);
    reading.charge_valid = read_word(0x0D, reading.charge_percent);

    constexpr uint8_t cell_commands[] = {0x3F, 0x3E, 0x3D, 0x3C};
    for (size_t i = 0; i < 4; ++i) {
        reading.cell_valid[i] = read_word(cell_commands[i], reading.cell_mv[i]);
    }

    if (!reading.temperature_valid || !reading.voltage_valid || !reading.charge_valid) {
        ESP_LOGW(TAG, "One or more standard battery measurements could not be read");
    }
    return reading;
}

void format_value(char *buffer, size_t buffer_size, bool valid, uint16_t value)
{
    if (!valid) {
        std::snprintf(buffer, buffer_size, "null");
        return;
    }
    std::snprintf(buffer, buffer_size, "%u", static_cast<unsigned>(value));
}

void format_temperature(char *buffer, size_t buffer_size, const BatteryReading &reading)
{
    if (!reading.temperature_valid) {
        std::snprintf(buffer, buffer_size, "null");
        return;
    }

    const double temperature_c = reading.temperature_deci_kelvin / 10.0 - 273.15;
    std::snprintf(buffer, buffer_size, "%.1f", temperature_c);
}

bool send_all(int socket, const char *data, size_t length)
{
    size_t sent = 0;
    while (sent < length) {
        const ssize_t result = send(socket, data + sent, length - sent, 0);
        if (result < 0 && errno == EINTR) {
            continue;
        }
        if (result <= 0) {
            ESP_LOGW(TAG, "Battery telemetry send failed: %s",
                     result < 0 ? std::strerror(errno) : "socket closed");
            return false;
        }
        sent += static_cast<size_t>(result);
    }
    return true;
}

void stream_battery_to_client(int client_socket)
{
    while (true) {
        const BatteryReading reading = read_battery();
        char temperature[16];
        char voltage[8];
        char charge[8];
        char cells[4][8];
        format_temperature(temperature, sizeof(temperature), reading);
        format_value(voltage, sizeof(voltage), reading.voltage_valid, reading.voltage_mv);
        format_value(charge, sizeof(charge), reading.charge_valid, reading.charge_percent);
        for (size_t i = 0; i < 4; ++i) {
            format_value(cells[i], sizeof(cells[i]), reading.cell_valid[i], reading.cell_mv[i]);
        }

        char telemetry[256];
        const int length = std::snprintf(
            telemetry, sizeof(telemetry),
            "{\"temperature_c\":%s,\"voltage_mv\":%s,\"charge_percent\":%s,"
            "\"cell1_mv\":%s,\"cell2_mv\":%s,\"cell3_mv\":%s,\"cell4_mv\":%s}\n",
            temperature, voltage, charge, cells[0], cells[1], cells[2], cells[3]);
        if (length <= 0 || length >= static_cast<int>(sizeof(telemetry))) {
            ESP_LOGE(TAG, "Unable to format battery telemetry");
            return;
        }
        if (!send_all(client_socket, telemetry, static_cast<size_t>(length))) {
            return;
        }

        vTaskDelay(pdMS_TO_TICKS(BATTERY_DATA_PERIOD_MS));
    }
}

void battery_server_task(void *)
{
    const int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server_socket < 0) {
        ESP_LOGE(TAG, "Unable to create battery TCP socket: %s", std::strerror(errno));
        vTaskDelete(nullptr);
        return;
    }

    int reuse_address = 1;
    if (setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR,
                   &reuse_address, sizeof(reuse_address)) < 0) {
        ESP_LOGW(TAG, "Unable to set battery SO_REUSEADDR: %s", std::strerror(errno));
    }

    sockaddr_in server_address{};
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(BATTERY_DATA_PORT);
    server_address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(server_socket, reinterpret_cast<sockaddr *>(&server_address),
             sizeof(server_address)) < 0 ||
        listen(server_socket, 1) < 0) {
        ESP_LOGE(TAG, "Unable to listen on battery TCP port %u: %s",
                 static_cast<unsigned>(BATTERY_DATA_PORT), std::strerror(errno));
        close(server_socket);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Battery telemetry server listening on TCP port %u",
             static_cast<unsigned>(BATTERY_DATA_PORT));

    while (true) {
        sockaddr_in client_address{};
        socklen_t address_length = sizeof(client_address);
        const int client_socket = accept(server_socket,
                                          reinterpret_cast<sockaddr *>(&client_address),
                                          &address_length);
        if (client_socket < 0) {
            ESP_LOGW(TAG, "Battery TCP accept failed: %s", std::strerror(errno));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        ESP_LOGI(TAG, "Battery telemetry client connected from %s",
                 inet_ntoa(client_address.sin_addr));
        stream_battery_to_client(client_socket);
        shutdown(client_socket, SHUT_RDWR);
        close(client_socket);
        ESP_LOGI(TAG, "Battery telemetry client disconnected");
    }
}
}

extern "C" esp_err_t battery_telemetry_start(void)
{
    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = GPIO_NUM_10;
    bus_config.scl_io_num = GPIO_NUM_9;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;

    esp_err_t err = i2c_new_master_bus(&bus_config, &battery_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to initialize battery I2C bus: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = BATTERY_I2C_ADDRESS;
    device_config.scl_speed_hz = BATTERY_I2C_SPEED_HZ;
    err = i2c_master_bus_add_device(battery_bus, &device_config, &battery_device);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to add battery to I2C bus: %s", esp_err_to_name(err));
        i2c_del_master_bus(battery_bus);
        battery_bus = nullptr;
        return err;
    }

    bool address_found = false;
    for (uint8_t address = 0x08; address < 0x78; ++address) {
        err = i2c_master_probe(battery_bus, address, 50);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "I2C device found at address 0x%02X", address);
            address_found = true;
        } else if (err != ESP_ERR_NOT_FOUND) {
            ESP_LOGW(TAG, "I2C probe failed at address 0x%02X: %s",
                     address, esp_err_to_name(err));
        }
    }
    if (!address_found) {
        ESP_LOGE(TAG, "No I2C devices responded during address scan");
    }

    if (xTaskCreate(battery_server_task, "battery_server", 6144,
                    nullptr, 5, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "Unable to start battery telemetry task");
        i2c_master_bus_rm_device(battery_device);
        battery_device = nullptr;
        i2c_del_master_bus(battery_bus);
        battery_bus = nullptr;
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
