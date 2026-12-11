// Follow mode: turret + drive to the pink crocs (YOLO on the laptop) + ultrasonic safety.
//
// ESP32:  idf.py -DBENCH_TEST=follow build flash monitor
// Laptop: python modes/follow_yolo.py   (from vision/, venv active)
//
// Same as mode_turret.cpp, plus:
//   - ultrasonicTask pings the HC-SR04 every 60 ms and stores the distance.
//   - Every frame header also carries that distance, so the laptop can plan around obstacles.
//   - SAFETY: controlTask never drives FORWARD when something is closer than kStopCm,
//     whatever the laptop says. Turning in place and reversing are still allowed.
//
// Header is '<HBBIff' (16 bytes), NOT turret's '<HBBIf': don't use turret.py with this firmware.
#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstring>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "config.hpp"
#include "Chassis.hpp"
#include "hardware/Camera.hpp"
#include "hardware/IMU.hpp"
#include "hardware/Motor.hpp"
#include "hardware/Ultrasonic.hpp"
#include "net/UdpLink.hpp"
#include "net/Wifi.hpp"
#include "pid/Pid.hpp"
#include "secrets.hpp"

static const char* TAG = "follow";

// ---- tuning ----
static constexpr float   kMaxTurn          = 1.0f;
static constexpr int64_t kCommandTimeoutUs = 300 * 1000;   // no command for 300 ms = stop
static constexpr int     kMaxImuFailures   = 10;           // 10 bad reads in a row = 100 ms blind
static constexpr float   kOnTargetDeg      = 0.5f;         // within this = on target, motors off
static constexpr float   kResumeDeg        = 1.0f;         // drift past this = start correcting
static constexpr float   kStopCm           = 25.0f;        // obstacle closer than this = no forward driving
static constexpr int64_t kSonarStaleUs     = 300 * 1000;   // no fresh sonar reading = treat as blocked

// ---- hardware ----
static Camera  cam;
static Wifi    wifi;
static UdpLink udp;
static IMU     imu;
static Pid     headingPid(0.1f, 0.0f, 0.007f, kMaxTurn);   // same as teleop; laptop can override
static Motor   left (config::kLeftEn,  config::kLeftIn1,  config::kLeftIn2,  LEDC_CHANNEL_0);
static Motor   right(config::kRightEn, config::kRightIn1, config::kRightIn2, LEDC_CHANNEL_1);
static Chassis chassis(left, right, 0.28f);
static Ultrasonic sonar(config::kUltrasonicTrig, config::kUltrasonicEcho);

// ---- shared between tasks ----
// controlTask writes the heading, cameraTask reads it. std::atomic makes each
// read/write happen in one go, so cameraTask never sees a half-written float.
static std::atomic<float> gHeading{0.0f};
// ultrasonicTask writes these. 999 = no echo (nothing within ~4 m).
static std::atomic<float>   gDistanceCm{999.0f};
static std::atomic<int64_t> gDistanceUs{0};   // when it was measured

static QueueHandle_t commandMailbox = nullptr;
static QueueHandle_t gainsMailbox   = nullptr;

// ---- laptop -> ESP32 (same as teleop) ----
struct WireCommand {   // struct.pack('<ff', speed, targetHeading)  -> 8 bytes
    float speed;
    float targetHeading;
};
struct WireGains {     // struct.pack('<fff', kp, ki, kd)           -> 12 bytes
    float kp, ki, kd;
};
struct Command {
    float   speed;
    float   targetHeading;
    int64_t receivedUs;
};

// ---- ESP32 -> laptop: one JPEG frame, cut into chunks ----
// Must match HEADER in vision/modes/follow_yolo.py: '<HBBIff'
struct __attribute__((packed)) ChunkHeader {
    uint16_t frameId;      // counts up every frame (wraps at 65535)
    uint8_t  chunkIndex;   // 0, 1, 2 ...
    uint8_t  chunkCount;   // how many chunks this frame has
    uint32_t frameLen;     // total JPEG bytes in the frame
    float    heading;      // gyro heading (deg) when the frame was grabbed
    float    distanceCm;   // latest ultrasonic distance (999 = no echo)
};
static_assert(sizeof(ChunkHeader) == 16, "header must be 16 bytes");

constexpr size_t kPacketSize = 1400;                               // under the ~1472 UDP limit
constexpr size_t kChunkData  = kPacketSize - sizeof(ChunkHeader);  // JPEG bytes per packet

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

// If the Wi-Fi send queue is full (errno 12), wait a tick and try again.
static bool sendWithRetry(const uint8_t* pkt, size_t len) {
    for (int attempt = 0; attempt < 3; attempt++) {
        if (udp.send(pkt, len)) return true;
        vTaskDelay(1);
    }
    return false;
}

// ---------------------------------------------------------------------------
// cameraTask: grab a frame, stamp it with the current heading, send it.
// ---------------------------------------------------------------------------
static void cameraTask(void*) {
    static uint8_t pkt[kPacketSize];   // static: keeps 1.4 KB off this task's stack
    uint16_t frameId      = 0;
    uint32_t framesSent   = 0;
    int64_t  lastReportUs = esp_timer_get_time();

    while (true) {
        camera_fb_t* fb = cam.grab();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(10));   // short: a long wait here is a visible video freeze
            continue;
        }
        // Read the heading right after the grab, so it matches this frame.
        float heading  = gHeading.load();
        float distance = gDistanceCm.load();

        size_t chunkCount = (fb->len + kChunkData - 1) / kChunkData;   // round up
        bool   ok = (chunkCount <= 255);                               // must fit a uint8_t

        for (size_t i = 0; ok && i < chunkCount; i++) {
            size_t start = i * kChunkData;
            size_t amt   = std::min(kChunkData, fb->len - start);

            ChunkHeader h = {};
            h.frameId    = frameId;
            h.chunkIndex = (uint8_t)i;
            h.chunkCount = (uint8_t)chunkCount;
            h.frameLen   = (uint32_t)fb->len;
            h.heading    = heading;
            h.distanceCm = distance;

            memcpy(pkt, &h, sizeof(h));
            memcpy(pkt + sizeof(h), fb->buf + start, amt);
            ok = sendWithRetry(pkt, sizeof(h) + amt);
        }

        cam.release(fb);
        frameId++;
        if (ok) framesSent++;

        int64_t now = esp_timer_get_time();
        if (now - lastReportUs >= 1000000) {
            ESP_LOGI(TAG, "%" PRIu32 " fps, heading %.1f deg", framesSent, heading);
            framesSent   = 0;
            lastReportUs = now;
        }
    }
}

// ---------------------------------------------------------------------------
// ultrasonicTask: one ping every 60 ms (the HC-SR04 needs ~60 ms for echoes to die).
// readCm() busy-waits up to ~30 ms, so this runs at low priority.
// ---------------------------------------------------------------------------
static void ultrasonicTask(void*) {
    while (true) {
        std::optional<float> d = sonar.readCm();
        gDistanceCm.store(d ? *d : 999.0f);
        gDistanceUs.store(esp_timer_get_time());
        vTaskDelay(pdMS_TO_TICKS(60));
    }
}

// ---------------------------------------------------------------------------
// netTask: receive commands / gains and drop them in the mailboxes.
// ---------------------------------------------------------------------------
static void netTask(void*) {
    while (true) {
        uint8_t buf[16];
        int n = udp.receive(buf, sizeof(buf), 100);

        if (n == (int)sizeof(WireGains)) {
            WireGains gains;
            memcpy(&gains, buf, sizeof(gains));
            xQueueOverwrite(gainsMailbox, &gains);
            continue;
        }
        if (n != (int)sizeof(WireCommand)) {
            continue;   // timeout or unknown packet
        }

        WireCommand wire;
        memcpy(&wire, buf, sizeof(wire));

        Command cmd;
        cmd.speed         = wire.speed;
        cmd.targetHeading = wire.targetHeading;
        cmd.receivedUs    = esp_timer_get_time();
        xQueueOverwrite(commandMailbox, &cmd);
    }
}

// ---------------------------------------------------------------------------
// controlTask: gyro heading + PID, 100 Hz. Same as teleop, plus it publishes
// the heading for cameraTask.
// ---------------------------------------------------------------------------
static void controlTask(void*) {
    const TickType_t period   = pdMS_TO_TICKS(10);
    TickType_t       lastWake = xTaskGetTickCount();
    int64_t          lastUs   = esp_timer_get_time();

    float     heading     = 0.0f;   // degrees, not wrapped
    int       imuFailures = 0;
    bool      active      = false;
    bool      correcting  = false;
    WireGains current     = {};

    while (true) {
        vTaskDelayUntil(&lastWake, period);

        int64_t nowUs = esp_timer_get_time();
        float   dt    = (nowUs - lastUs) / 1e6f;
        lastUs = nowUs;

        // 0) New gains?
        WireGains gains;
        if (xQueueReceive(gainsMailbox, &gains, 0) == pdTRUE &&
            (gains.kp != current.kp || gains.ki != current.ki || gains.kd != current.kd)) {
            headingPid.setGains(gains.kp, gains.ki, gains.kd);
            headingPid.reset();
            current = gains;
            ESP_LOGI(TAG, "gains: kp=%.4f ki=%.4f kd=%.4f", gains.kp, gains.ki, gains.kd);
        }

        // 1) Heading from the gyro
        std::optional<float> rate = imu.readYawRate();
        if (rate) {
            heading += *rate * dt;
            gHeading.store(heading);
            imuFailures = 0;
        } else if (++imuFailures >= kMaxImuFailures) {
            chassis.stop();
            headingPid.reset();
            active = false;
            continue;
        }

        // 2) Fresh command?
        Command cmd;
        bool have  = (xQueuePeek(commandMailbox, &cmd, 0) == pdTRUE);
        bool fresh = have && (nowUs - cmd.receivedUs) < kCommandTimeoutUs;

        if (!fresh) {
            if (active) {
                ESP_LOGW(TAG, "no command: stopping");
                chassis.stop();
                headingPid.reset();
                active = false;
            }
            continue;
        }
        active = true;

        // 3) PID with an on-target zone (hysteresis), then drive
        float error = cmd.targetHeading - heading;
        if (correcting && std::fabs(error) < kOnTargetDeg) {
            correcting = false;
            headingPid.reset();
        } else if (!correcting && std::fabs(error) > kResumeDeg) {
            correcting = true;
        }

        float turn  = correcting ? headingPid.update(error, dt) : 0.0f;
        float speed = std::clamp(cmd.speed, -1.0f, 1.0f);

        // 4) Safety: no forward driving into something close (or if the sonar went quiet).
        bool sonarFresh = (nowUs - gDistanceUs.load()) < kSonarStaleUs;
        if (speed > 0.0f && (!sonarFresh || gDistanceCm.load() < kStopCm)) {
            speed = 0.0f;
        }
        chassis.drive(speed, turn);
    }
}

extern "C" void app_main() {
    commandMailbox = xQueueCreate(1, sizeof(Command));
    gainsMailbox   = xQueueCreate(1, sizeof(WireGains));
    if (commandMailbox == nullptr || gainsMailbox == nullptr) {
        ESP_LOGE(TAG, "no memory for mailboxes");
        return;
    }

    // Motors first, so they're definitely stopped while everything else starts.
    ESP_ERROR_CHECK(Motor::initTimer(config::kMotorPwmHz));
    ESP_ERROR_CHECK(chassis.begin());

    // Camera and IMU share one I2C bus: create it once, before both.
    i2c_master_bus_handle_t bus = createI2cBus();
    ESP_ERROR_CHECK(cam.begin());

    // The OV2640 starts with neutral image settings, which look washed out indoors.
    // These are sent to the sensor over I2C. Each goes -2..2; pink pops at saturation 2.
    if (sensor_t* s = esp_camera_sensor_get()) {
        s->set_saturation(s, 2);   // stronger colours: pink stands out from the floor
        s->set_contrast(s, 2);     // washed-out image -> more contrast
        s->set_whitebal(s, 1);     // auto white balance on
        s->set_awb_gain(s, 1);
        s->set_lenc(s, 1);         // lens correction: evens out brightness across the image
        s->set_raw_gma(s, 1);      // gamma correction: less milky/flat
        s->set_bpc(s, 1);          // black pixel correction: hides stuck-dark pixels
        s->set_wpc(s, 1);          // white pixel correction: hides stuck-bright pixels
        s->set_dcw(s, 1);          // capture bigger, shrink to QVGA: sharper, less noise

        // Exposure: MANUAL and short, so the image doesn't smear while the car moves.
        // (Auto exposure picks long exposures indoors = motion blur.)
        // Too dark? Raise kAecValue, or better, add light. Too blurry when moving? Lower it.
        // Exposure: AUTO (what the training recordings used)
        s->set_exposure_ctrl(s, 1);                  // 1 = auto exposure
        s->set_ae_level(s, 0);                       // auto's target brightness (-2..2)
        s->set_aec2(s, 0);
        s->set_gain_ctrl(s, 1);                      // auto gain
        s->set_gainceiling(s, GAINCEILING_4X);       // 8X = the setting used for the good recordings
        s->set_brightness(s, 0);                   // (-2..2)

        s->set_wb_mode(s, 0);                        // 0 = auto white balance
    }

    ESP_ERROR_CHECK(imu.begin(bus));
    ESP_ERROR_CHECK(sonar.begin());

    // Wi-Fi: keep waiting instead of rebooting if the hotspot is slow.
    if (wifi.begin(secrets::kWifiSsid, secrets::kWifiPassword) != ESP_OK) {
        while (!wifi.isConnected()) {
            ESP_LOGW(TAG, "waiting for Wi-Fi...");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_ERROR_CHECK(udp.begin(secrets::kLaptopIp, 5000, 5001));

    // Gyro calibration needs the car still. If it gets bumped, retry instead of rebooting.
    esp_err_t err;
    while ((err = imu.calibrate()) != ESP_OK) {
        ESP_LOGW(TAG, "gyro calibration failed (%s): keep the car still, retrying",
                 esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGI(TAG, "ready");

    // Core 0: Wi-Fi lives here anyway. Core 1: control loop, undisturbed.
    if (xTaskCreatePinnedToCore(cameraTask,  "camera",  4096, nullptr, 3, nullptr, 0) != pdPASS ||
        xTaskCreatePinnedToCore(netTask,     "net",     4096, nullptr, 4, nullptr, 0) != pdPASS ||
        xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1) != pdPASS ||
        // Core 1, low priority: the control loop can interrupt it (costs a few mm of accuracy).
        xTaskCreatePinnedToCore(ultrasonicTask, "sonar", 3072, nullptr, 2, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "failed to create tasks");
    }
}
