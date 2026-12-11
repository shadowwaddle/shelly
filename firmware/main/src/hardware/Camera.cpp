#include "hardware/Camera.hpp"
#include "config.hpp"
#include "esp_camera.h"
#include "esp_camera_af.h"
#include "esp_err.h"
#include "esp_log.h"
#include "hal/i2c_types.h"
#include "hal/ledc_types.h"
#include "sensor.h"


static const char* TAG = "Camera";

esp_err_t Camera::begin() {
    // Initialize all the pins
    camera_config_t cfg = {};
    cfg.pin_pwdn = -1;
    cfg.pin_reset = -1;
    cfg.pin_xclk = config::kCamXclk;
    cfg.sccb_i2c_port = I2C_NUM_0;
    cfg.pin_sccb_sda = -1;
    cfg.pin_sccb_scl = -1;
    cfg.pin_d0 = config::kCamD0;
    cfg.pin_d1 = config::kCamD1;
    cfg.pin_d2 = config::kCamD2;
    cfg.pin_d3 = config::kCamD3;
    cfg.pin_d4 = config::kCamD4;
    cfg.pin_d5 = config::kCamD5;
    cfg.pin_d6 = config::kCamD6;
    cfg.pin_d7 = config::kCamD7;
    cfg.pin_vsync = config::kCamVsync;
    cfg.pin_href = config::kCamHref;
    cfg.pin_pclk = config::kCamPclk;
    cfg.xclk_freq_hz = 20000000; // Clock speed
    cfg.pixel_format = PIXFORMAT_JPEG;
    cfg.frame_size = FRAMESIZE_QVGA;
    cfg.jpeg_quality = 8;   // lower = more detail, bigger frames. 6 made frames up to ~15 KB = FB-OVF freezes
    // Without PSRAM the driver's default JPEG buffer is w*h/5 = 15,360 bytes at QVGA, and busy
    // scenes overflowed it (frame dropped = video freeze). 24 KB each (x2 buffers = 48 KB of DRAM)
    // gives plenty of headroom.
    cfg.jpeg_buffer_size = 24 * 1024;
    cfg.fb_count = 2;
    cfg.grab_mode = CAMERA_GRAB_LATEST;
    cfg.fb_location = CAMERA_FB_IN_DRAM;
    cfg.ledc_timer = LEDC_TIMER_1;
    cfg.ledc_channel = LEDC_CHANNEL_2;

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed");
        return err;
    }

    return ESP_OK;
}
camera_fb_t* Camera::grab() {
    
    camera_fb_t * fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(TAG, "Camera capture failed!");
        return nullptr;
    }
    return fb;
}

void Camera::release(camera_fb_t* fb) {
    if (fb) {
        esp_camera_fb_return(fb);
    }
}
