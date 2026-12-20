#include "flight_controller.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr const char* kTag = "MAIN";
fc::FlightController g_fc;
}  // namespace

extern "C" void app_main(void) {
    ESP_LOGI(kTag, "Booting 8520 Micro Quadcopter Flight Controller (ESP-IDF C++20)...");
    ESP_ERROR_CHECK(g_fc.init());

    // Keep disarmed on boot until RC / ESP-NOW / BLE setpoint arms the controller
    g_fc.set_setpoint(fc::Setpoint{
        .throttle = 0.0f,
        .roll_rad = 0.0f,
        .pitch_rad = 0.0f,
        .yaw_rate_rad_s = 0.0f,
        .armed = false,
    });

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(2);  // 500 Hz

    while (true) {
        g_fc.step();
        vTaskDelayUntil(&last_wake, period);
    }
}
