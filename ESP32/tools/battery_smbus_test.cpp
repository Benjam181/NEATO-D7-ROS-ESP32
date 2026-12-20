// Standalone SMBus battery test for ESP-IDF 5.2 or newer.
#include <cstdint>
#include <cstdio>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
i2c_master_bus_handle_t bus;
i2c_master_dev_handle_t battery;

bool read_word(uint8_t command, uint16_t &value)
{
    uint8_t data[2];
    if (i2c_master_transmit_receive(battery, &command, 1, data, 2, 100) != ESP_OK) {
        return false;
    }

    value = static_cast<uint16_t>(data[0]) |
            (static_cast<uint16_t>(data[1]) << 8);
    return true;
}

void print_word(const char *name, uint8_t command, const char *unit)
{
    uint16_t value;
    if (read_word(command, value)) {
        std::printf("%s: %u %s\n", name, static_cast<unsigned>(value), unit);
    } else {
        std::printf("%s: pas de réponse\n", name);
    }
}
}

extern "C" void app_main(void)
{
    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = GPIO_NUM_10;
    bus_config.scl_io_num = GPIO_NUM_9;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));

    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = 0x0B;
    device_config.scl_speed_hz = 10000;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &battery));

    while (true) {
        std::printf("Scan I2C...\n");
        for (int address = 0x08; address < 0x78; ++address) {
            if (i2c_master_probe(bus, address, 50) == ESP_OK) {
                std::printf("  Périphérique à 0x%02X\n", address);
            }
        }

        uint16_t temperature;
        if (read_word(0x08, temperature)) {
            std::printf("Température: %.1f C\n", temperature / 10.0 - 273.15);
        } else {
            std::printf("Température: pas de réponse\n");
        }

        print_word("Tension", 0x09, "mV");
        print_word("Charge", 0x0D, "%");
        print_word("Groupe 1", 0x3F, "mV");
        print_word("Groupe 2", 0x3E, "mV");
        print_word("Groupe 3", 0x3D, "mV");
        print_word("Groupe 4", 0x3C, "mV");
        std::printf("\n");

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
