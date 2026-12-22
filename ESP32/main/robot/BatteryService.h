#pragma once

#include <cstddef>

#include "driver/i2c_master.h"
#include "esp_err.h"

namespace robot {

class BatteryService {
public:
    esp_err_t init();
    bool format_telemetry(char *buffer, size_t buffer_size) const;

private:
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t device_ = nullptr;
};

}
