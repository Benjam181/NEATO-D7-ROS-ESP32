#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t robot_error_logging_initialize(void);
esp_err_t robot_services_start(void);

#ifdef __cplusplus
}
#endif
