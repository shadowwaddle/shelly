// Live camera view: stream JPEG frames to the laptop over UDP.
// ESP32:  idf.py -DBENCH_TEST=view build flash monitor
// Laptop: python net/view_stream.py   (start it first)
//
// A frame (~5-15 KB) is too big for one UDP packet, so it's cut into chunks.
// Every chunk starts with a small header so the laptop can put the frame
// back together and notice when a chunk went missing.
#include <algorithm>
#include <cinttypes>
#include <cstring>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "config.hpp"
#include "hardware/Camera.hpp"
#include "net/UdpLink.hpp"
#include "net/Wifi.hpp"
#include "secrets.hpp"

static const char* TAG = "test_view";

static Camera  cam;
static Wifi    wifi;
static UdpLink udp;

// ---- chunk format (must match view_stream.py: '<HBBI') ----
// __attribute__((packed)) = no hidden padding bytes, so the layout is exactly 8 bytes.
struct __attribute__((packed)) ChunkHeader {
    uint16_t frameId;      // counts up every frame (wraps at 65535)
    uint8_t  chunkIndex;   // 0, 1, 2 ...
    uint8_t  chunkCount;   // how many chunks this frame has
    uint32_t frameLen;     // total JPEG bytes in the frame
};
static_assert(sizeof(ChunkHeader) == 8, "header must be 8 bytes");

constexpr size_t kPacketSize = 1400;                              // stays under the ~1472 UDP limit
constexpr size_t kChunkData  = kPacketSize - sizeof(ChunkHeader); // JPEG bytes per packet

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

// Send one packet. If the Wi-Fi send queue is full (errno 12), wait a tick and retry.
static bool sendWithRetry(const uint8_t* pkt, size_t len) {
    for (int attempt = 0; attempt < 3; attempt++) {
        if (udp.send(pkt, len)) return true;
        vTaskDelay(1);
    }
    return false;
}

extern "C" void app_main() {
    // Camera first: it doesn't need the network.
    createI2cBus();
    ESP_ERROR_CHECK(cam.begin());

    // Wi-Fi: keep waiting instead of rebooting if the hotspot is slow.
    if (wifi.begin(secrets::kWifiSsid, secrets::kWifiPassword) != ESP_OK) {
        while (!wifi.isConnected()) {
            ESP_LOGW(TAG, "waiting for Wi-Fi...");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_ERROR_CHECK(udp.begin(secrets::kLaptopIp, 5000, 5001));

    uint16_t frameId     = 0;
    uint32_t framesSent  = 0;
    int64_t  lastReportUs = esp_timer_get_time();
    uint8_t  pkt[kPacketSize];

    while (true) {
        camera_fb_t* fb = cam.grab();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        size_t chunkCount = (fb->len + kChunkData - 1) / kChunkData;   // round up
        bool   ok = (chunkCount <= 255);   // must fit in a uint8_t

        for (size_t i = 0; ok && i < chunkCount; i++) {
            size_t start = i * kChunkData;
            size_t amt   = std::min(kChunkData, fb->len - start);

            ChunkHeader h = {};
            h.frameId    = frameId;
            h.chunkIndex = (uint8_t)i;
            h.chunkCount = (uint8_t)chunkCount;
            h.frameLen   = (uint32_t)fb->len;

            memcpy(pkt, &h, sizeof(h));                          // header first...
            memcpy(pkt + sizeof(h), fb->buf + start, amt);       // ...then this slice of JPEG
            ok = sendWithRetry(pkt, sizeof(h) + amt);
        }

        size_t len = fb->len;
        cam.release(fb);   // done with the buffer: give it back right away
        frameId++;
        if (ok) framesSent++;

        // Once a second: how fast are we going?
        int64_t now = esp_timer_get_time();
        if (now - lastReportUs >= 1000000) {
            ESP_LOGI(TAG, "%" PRIu32 " fps, last frame %u bytes in %u chunks",
                     framesSent, (unsigned)len, (unsigned)chunkCount);
            framesSent   = 0;
            lastReportUs = now;
        }
    }
}
