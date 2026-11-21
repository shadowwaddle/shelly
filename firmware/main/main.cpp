// main.cpp: Milestone 1: drive forward slowly, stop at obstacles.
#include "driver/i2c_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

#include "config.hpp"
#include "Chassis.hpp"
#include "hal/ledc_types.h"
#include "hardware/Motor.hpp"
#include "hardware/Ultrasonic.hpp"
#include "hardware/IMU.hpp"
#include "hardware/Camera.hpp"

#include "net/UdpLink.hpp"
#include "net/Wifi.hpp"
#include "secrets.hpp"

#include "pid/Pid.hpp"

static const char* TAG = "main";

// Initialize all hardware

// Motors & Chassis
static Motor leftMotor (config::kLeftEn, config::kLeftIn1, config::kLeftIn2, LEDC_CHANNEL_0);
static Motor rightMotor (config::kRightEn, config::kRightIn1, config::kRightIn2, LEDC_CHANNEL_1);
static Chassis chassis (leftMotor, rightMotor, 0.0f);

// Peripherals
static Ultrasonic sonar ( config::kUltrasonicTrig, config::kUltrasonicEcho);
static IMU imu;
static Camera cam;

// Comms
static UdpLink udp;
static Wifi wifi;


static void delayMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

extern "C" void app_main() {
    ESP_ERROR_CHECK(Motor::initTimer(config::kMotorPwmHz));
    ESP_ERROR_CHECK(chassis.begin());
}