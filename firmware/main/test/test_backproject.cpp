#include "driver/i2c_types.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include "config.hpp"
#include "hardware/Camera.hpp"

static const char * TAG = "backproject";