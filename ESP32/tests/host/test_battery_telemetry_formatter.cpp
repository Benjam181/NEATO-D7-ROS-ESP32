#include "BatteryTelemetryFormatter.h"
#include "TestAssertions.h"

#include <cstring>

int main()
{
    robot::BatteryReading reading{};
    reading.temperature_valid = true;
    reading.temperature_deci_kelvin = 3000;
    reading.voltage_valid = true;
    reading.voltage_mv = 14000;
    reading.charge_valid = true;
    reading.charge_percent = 75;
    for (size_t i = 0; i < 4; ++i) {
        reading.cell_valid[i] = true;
        reading.cell_mv[i] = static_cast<uint16_t>(3500 + i);
    }

    char buffer[256];
    expect(robot::format_battery_telemetry(reading, buffer, sizeof(buffer)),
           "valid telemetry formats successfully");
    const char expected[] =
        "{\"temperature_c\":26.9,\"voltage_mv\":14000,\"charge_percent\":75,"
        "\"cell1_mv\":3500,\"cell2_mv\":3501,\"cell3_mv\":3502,"
        "\"cell4_mv\":3503}\n";
    expect(std::strcmp(buffer, expected) == 0, "telemetry JSON shape and values");

    robot::BatteryReading unavailable{};
    expect(robot::format_battery_telemetry(unavailable, buffer, sizeof(buffer)),
           "unavailable readings format successfully");
    const char null_values[] =
        "{\"temperature_c\":null,\"voltage_mv\":null,\"charge_percent\":null,"
        "\"cell1_mv\":null,\"cell2_mv\":null,\"cell3_mv\":null,"
        "\"cell4_mv\":null}\n";
    expect(std::strcmp(buffer, null_values) == 0, "invalid readings become JSON null");

    char too_small[8];
    expect(!robot::format_battery_telemetry(reading, too_small, sizeof(too_small)),
           "undersized output buffer is reported");
    expect(!robot::format_battery_telemetry(reading, nullptr, sizeof(buffer)),
           "null output buffer is rejected");
    expect(!robot::format_battery_telemetry(reading, buffer, 0),
           "zero-sized output buffer is rejected");
}
