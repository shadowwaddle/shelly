// Camera signal check: are DCLK, VSYNC and HREF actually toggling?
// Run: idf.py -DBENCH_TEST=camsig build flash monitor
//
// The camera talks over I2C fine, but frames time out. This counts how many
// times each timing line changes level in one second, so you can see which
// wire (if any) is dead.
//
//   DCLK  big number   -> camera is clocking out pixels
//   VSYNC ~20-60       -> new frames are starting (each frame = 2 changes)
//   HREF  big number   -> rows of pixels are being sent
//   0 on a line        -> that signal never reaches the ESP32
#include <cinttypes>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "config.hpp"
#include "hardware/Camera.hpp"

static const char* TAG = "test_camsig";
static Camera cam;

// Same bus as the IMU; the camera shares it (sccb_i2c_port = I2C_NUM_0).
static i2c_master_bus_handle_t createI2cBus() {
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port          = I2C_NUM_0;
    cfg.sda_io_num        = config::kImuSda;
    cfg.scl_io_num        = config::kImuScl;
    cfg.clk_source        = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}

extern "C" void app_main() {
    createI2cBus();

    // begin() configures the sensor over I2C, which makes it start streaming.
    // If this fails, the problem is I2C/power, not the video wires.
    esp_err_t err = cam.begin();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "camera begin failed (%s), fix I2C first", esp_err_to_name(err));
        return;
    }

    // The camera driver already set these pins as inputs, so we can read them.
    // Data lines: in JPEG mode each should toggle thousands of times a second.
    // A line with 0 changes is disconnected; 100% high or 0% high is stuck.
    const gpio_num_t pins[]  = { config::kCamPclk, config::kCamVsync, config::kCamHref,
                                 config::kCamD0, config::kCamD1, config::kCamD2, config::kCamD3,
                                 config::kCamD4, config::kCamD5, config::kCamD6, config::kCamD7 };
    const char*      names[] = { "DCLK", "VSYNC", "HREF",
                                 "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7" };
    constexpr int    kNumPins = sizeof(pins) / sizeof(pins[0]);

    ESP_LOGI(TAG, "counting level changes on DCLK=%d VSYNC=%d HREF=%d",
             pins[0], pins[1], pins[2]);

    while (true) {
        uint32_t changes[kNumPins] = {};
        int      prev[kNumPins];
        int      highReads[kNumPins] = {};
        uint32_t reads = 0;

        for (int i = 0; i < kNumPins; i++) {
            prev[i] = gpio_get_level(pins[i]);
        }

        // Busy-loop for 1 second. No delay inside, or we'd miss most changes.
        // (1 s is well under the 5 s task watchdog.)
        int64_t endUs = esp_timer_get_time() + 1000000;
        while (esp_timer_get_time() < endUs) {
            for (int i = 0; i < kNumPins; i++) {
                int level = gpio_get_level(pins[i]);
                if (level != prev[i]) {
                    changes[i]++;
                    prev[i] = level;
                }
                highReads[i] += level;
            }
            reads++;
        }

        // Changes per second, plus % of reads that were HIGH.
        // A dead line shows 0 changes and either 0% (stuck low) or 100% (stuck high).
        for (int i = 0; i < kNumPins; i++) {
            ESP_LOGI(TAG, "%-5s: %7" PRIu32 " changes/s, high %3" PRIu32 "%%",
                     names[i], changes[i], (uint32_t)highReads[i] * 100 / reads);
        }
        ESP_LOGI(TAG, "---- (%" PRIu32 " reads) ----", reads);

        vTaskDelay(pdMS_TO_TICKS(500));   // let the idle task run between rounds
    }
}
