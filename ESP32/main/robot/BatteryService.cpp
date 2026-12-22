#include "BatteryService.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "BatteryTelemetryFormatter.h"

namespace robot {

namespace {
constexpr char TAG[] = "battery_service";
constexpr uint8_t BATTERY_I2C_ADDRESS = 0x0B;
constexpr uint32_t BATTERY_I2C_SPEED_HZ = 10000;

bool read_word(i2c_master_dev_handle_t device, uint8_t command, uint16_t &value)
{
    uint8_t response[2];
    const esp_err_t err = i2c_master_transmit_receive(
        device, &command, sizeof(command), response, sizeof(response), 100);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SMBus command 0x%02X failed: %s",
                 command, esp_err_to_name(err));
        return false;
    }

    value = static_cast<uint16_t>(response[0]) |
            (static_cast<uint16_t>(response[1]) << 8);
    return true;
}

}

esp_err_t BatteryService::init()
{
    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = GPIO_NUM_10;
    bus_config.scl_io_num = GPIO_NUM_9;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;

    esp_err_t err = i2c_new_master_bus(&bus_config, &bus_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to initialize I2C bus: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = BATTERY_I2C_ADDRESS;
    device_config.scl_speed_hz = BATTERY_I2C_SPEED_HZ;
    err = i2c_master_bus_add_device(bus_, &device_config, &device_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to add battery device to I2C bus: %s",
                 esp_err_to_name(err));
        i2c_del_master_bus(bus_);
        bus_ = nullptr;
        return err;
    }

    return ESP_OK;
}

bool BatteryService::format_telemetry(char *buffer, size_t buffer_size) const
{
    BatteryReading reading{};
    reading.temperature_valid = read_word(device_, 0x08, reading.temperature_deci_kelvin);
    reading.voltage_valid = read_word(device_, 0x09, reading.voltage_mv);
    reading.charge_valid = read_word(device_, 0x0D, reading.charge_percent);

    constexpr uint8_t cell_commands[] = {0x3F, 0x3E, 0x3D, 0x3C};
    for (size_t i = 0; i < 4; ++i) {
        reading.cell_valid[i] = read_word(device_, cell_commands[i], reading.cell_mv[i]);
    }

    if (!format_battery_telemetry(reading, buffer, buffer_size)) {
        ESP_LOGE(TAG, "Unable to format battery telemetry");
        return false;
    }
    return true;
}

}
