#include "esp_camera.h"
#include "esp_err.h"
#include <algorithm>
#include "freertos/idf_additions.h"
#include "hardware/Camera.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "config.hpp"
#include "net/UdpLink.hpp"
#include "net/Wifi.hpp"
#include "secrets.hpp"

static const char * TAG = "test_stream";

static Camera cam;
static UdpLink udp;
static Wifi wifi;

static QueueHandle_t  


extern "C" void app_main() {
    bool hasCommand = true;
    int error;

    ESP_ERROR_CHECK(wifi.begin(secrets::kWifiSsid, secrets::kWifiPassword));
    ESP_ERROR_CHECK(udp.begin(secrets::kLaptopIp, 5000, 5001));

    ESP_ERROR_CHECK(cam.begin());
    camera_fb_t* fb = cam.grab();
    if (!fb) {
        ESP_LOGE(TAG, "buf is missing a value");
        return;
    }

    constexpr size_t kChunkSize = 1400;
    size_t numChunks = (fb->len + kChunkSize - 1) / kChunkSize;

    for (size_t i = 0; i < numChunks; i++) {
        size_t start     = i * kChunkSize;           // first byte of this slice
        size_t remaining = fb->len - start;          // bytes left from here to the end
        size_t amt       = std::min(kChunkSize, remaining);  // last slice is shorter

        udp.send(fb->buf + start, amt);
    }
    cam.release(fb);
    int n = udp.receive(&error, sizeof(error), 2000); 
    if (n != (size_t)sizeof(error)) {
        hasCommand = false; // Stop driving if this is so...
    } else {
        hasCommand = true;
    }  
    
}