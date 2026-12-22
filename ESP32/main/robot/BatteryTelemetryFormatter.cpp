#include "BatteryTelemetryFormatter.h"

#include <cstdio>

namespace robot {

namespace {
void format_value(char *buffer, size_t buffer_size, bool valid, uint16_t value)
{
    if (!valid) {
        std::snprintf(buffer, buffer_size, "null");
        return;
    }
    std::snprintf(buffer, buffer_size, "%u", static_cast<unsigned>(value));
}
}

bool format_battery_telemetry(const BatteryReading &reading,
                              char *buffer,
                              size_t buffer_size)
{
    if (buffer == nullptr || buffer_size == 0) {
        return false;
    }

    char temperature[16];
    if (reading.temperature_valid) {
        const double temperature_c =
            reading.temperature_deci_kelvin / 10.0 - 273.15;
        std::snprintf(temperature, sizeof(temperature), "%.1f", temperature_c);
    } else {
        std::snprintf(temperature, sizeof(temperature), "null");
    }

    char voltage[8];
    char charge[8];
    char cells[4][8];
    format_value(voltage, sizeof(voltage), reading.voltage_valid, reading.voltage_mv);
    format_value(charge, sizeof(charge), reading.charge_valid, reading.charge_percent);
    for (size_t i = 0; i < 4; ++i) {
        format_value(cells[i], sizeof(cells[i]), reading.cell_valid[i], reading.cell_mv[i]);
    }

    const int length = std::snprintf(
        buffer, buffer_size,
        "{\"temperature_c\":%s,\"voltage_mv\":%s,\"charge_percent\":%s,"
        "\"cell1_mv\":%s,\"cell2_mv\":%s,\"cell3_mv\":%s,\"cell4_mv\":%s}\n",
        temperature, voltage, charge, cells[0], cells[1], cells[2], cells[3]);
    return length > 0 && static_cast<size_t>(length) < buffer_size;
}

}
