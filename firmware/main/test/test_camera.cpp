#include "driver/i2c_types.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include "config.hpp"
#include "hardware/Camera.hpp"

static const char * TAG = "test_camera";
static Camera cam;

extern "C" void app_main() {
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port          = I2C_NUM_0;
    cfg.sda_io_num        = config::kImuSda;
    cfg.scl_io_num        = config::kImuScl;
    cfg.clk_source        = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));


    esp_err_t probe = i2c_master_probe(bus, 0x30,  1000);
    if (probe != ESP_OK) {
        ESP_LOGE(TAG, "Did not find device!");
    }

    ESP_ERROR_CHECK(cam.begin());

    camera_fb_t* buf = cam.grab();
    if (!buf) {
        ESP_LOGE(TAG, "you're cooked lwk");
    }
    ESP_LOGE(TAG, "Showing length, width, and height.", buf->len, buf->width, buf->height);

    
    cam.release(buf);
    vTaskDelay(pdMS_TO_TICKS(500));
    
}