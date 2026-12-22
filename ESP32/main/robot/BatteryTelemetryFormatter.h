#pragma once

#include <cstddef>
#include <cstdint>

namespace robot {

struct BatteryReading {
    bool temperature_valid = false;
    uint16_t temperature_deci_kelvin = 0;
    bool voltage_valid = false;
    uint16_t voltage_mv = 0;
    bool charge_valid = false;
    uint16_t charge_percent = 0;
    bool cell_valid[4]{};
    uint16_t cell_mv[4]{};
};

bool format_battery_telemetry(const BatteryReading &reading,
                              char *buffer,
                              size_t buffer_size);

}
