#include "esp_camera.h"
#include "esp_err.h"
#include <algorithm>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "config.hpp"
#include "hardware/IMU.hpp"
#include "hardware/Motor.hpp"
#include "Chassis.hpp"
#include "pid/Pid.hpp"
#include "net/UdpLink.hpp"
#include "net/Wifi.hpp"
#include "secrets.hpp"
#include "esp_timer.h"
#include "freertos/queue.h"

static const char * TAG = "test_teleop";

static UdpLink udp;
static Wifi wifi;
static IMU imu;

static constexpr float   kMaxTurn          = 0.5f;          // start gentle
static constexpr int64_t kCommandTimeoutUs = 300 * 1000;    // 300 ms
static constexpr int     kMaxImuFailures   = 10;            // 10 bad reads in a row = 100 ms blind

static Pid headingPid(0.02f, 0.0f, 0.002f, kMaxTurn);       // error in degrees → turn

static Motor   left (config::kLeftEn,  config::kLeftIn1,  config::kLeftIn2,  LEDC_CHANNEL_0);
static Motor   right(config::kRightEn, config::kRightIn1, config::kRightIn2, LEDC_CHANNEL_1);
static Chassis chassis(left, right, 0.3f);   // deadband 0: we're measuring it

// Exactly what Python sends: struct.pack('<ff', speed, targetHeading)  → 8 bytes
struct WireCommand {
    float speed;           // -1..1 forward power
    float targetHeading;   // degrees
};

// What the control task gets: the wire data plus when it arrived
struct Command {
    float   speed;
    float   targetHeading;
    int64_t receivedUs;    // esp_timer_get_time() when it arrived
};

static QueueHandle_t commandMailbox = nullptr;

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

static void netTask(void*) {
    while (true) {
        WireCommand wire;
        int n = udp.receive(&wire, sizeof(wire), 100);   // wait up to 100 ms
        if (n != (int)sizeof(wire)) {
            continue;   // timeout or wrong-size packet: ignore it
        }

        Command cmd;
        cmd.speed         = wire.speed;
        cmd.targetHeading = wire.targetHeading;
        cmd.receivedUs    = esp_timer_get_time();

        xQueueOverwrite(commandMailbox, &cmd);   // replace whatever was there
    }
}

static void controlTask(void*) {
    const TickType_t period   = pdMS_TO_TICKS(10);          // 100 Hz
    TickType_t       lastWake = xTaskGetTickCount();
    int64_t          lastUs   = esp_timer_get_time();

    float heading     = 0.0f;    // degrees, NOT wrapped (400° is fine)
    int   imuFailures = 0;
    bool  active      = false;   // were we driving last loop?

    while (true) {
        vTaskDelayUntil(&lastWake, period);

        // Real time since last loop (in seconds), in case a loop ran late.
        int64_t nowUs = esp_timer_get_time();
        float   dt    = (nowUs - lastUs) / 1e6f;
        lastUs = nowUs;

        // ---- 1) Update heading from the gyro ----
        std::optional<float> rate = imu.readYawRate();
        if (rate) {
            heading += *rate * dt;
            imuFailures = 0;
        } else if (++imuFailures >= kMaxImuFailures) {
            // Blind for too long: stop until the IMU recovers.
            chassis.stop();
            headingPid.reset();
            active = false;
            continue;
        }
        // (one or two failed reads: keep the old heading and carry on)

        // ---- 2) Get the latest command and check it's fresh ----
        Command cmd;
        bool have  = (xQueuePeek(commandMailbox, &cmd, 0) == pdTRUE);
        bool fresh = have && (nowUs - cmd.receivedUs) < kCommandTimeoutUs;

        if (!fresh) {
            if (active) {                       // only on the change, so we don't spam
                ESP_LOGW(TAG, "no command: stopping");
                chassis.stop();
                headingPid.reset();
                active = false;
            }
            continue;
        }
        active = true;

        // ---- 3) Heading PID → turn, then drive ----
        float error = cmd.targetHeading - heading;
        float turn  = headingPid.update(error, dt);
        chassis.drive(std::clamp(cmd.speed, -1.0f, 1.0f), turn);
    }
}

extern "C" void app_main() {

    commandMailbox = xQueueCreate(1, sizeof(Command));   // 1 slot, each slot = one Command
    if (commandMailbox == nullptr) {
        ESP_LOGE(TAG, "no memory for command mailbox");
        return;
    }

    ESP_ERROR_CHECK(wifi.begin(secrets::kWifiSsid, secrets::kWifiPassword));
    ESP_ERROR_CHECK(udp.begin(secrets::kLaptopIp, 5000, 5001));

    i2c_master_bus_handle_t bus = createI2cBus();

    ESP_ERROR_CHECK(Motor::initTimer(config::kMotorPwmHz));
    ESP_ERROR_CHECK(chassis.begin());

    ESP_ERROR_CHECK(imu.begin(bus));
    ESP_ERROR_CHECK(imu.calibrate());

    if (xTaskCreatePinnedToCore(netTask, "net", 4096, nullptr, 4, nullptr, 0) != pdPASS) {
        ESP_LOGE(TAG, "failed to create net task");
    }

    if (xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "failed to create control task");
    }
}

