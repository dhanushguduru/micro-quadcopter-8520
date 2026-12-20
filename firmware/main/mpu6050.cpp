#include "mpu6050.hpp"

#include <cmath>
#include <numbers>
#include "config.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace fc {

namespace {
constexpr const char* kTag = "MPU6050";
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegSmplrtDiv = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegWhoAmI = 0x75;

// +-500 dps -> 65.5 LSB/(deg/s), +-4g -> 8192 LSB/g
constexpr float kGyroLsbPerDegS = 65.5f;
constexpr float kAccelLsbPerG = 8192.0f;
constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0f;
}  // namespace

Mpu6050::~Mpu6050() {
    if (dev_) i2c_master_bus_rm_device(dev_);
    if (bus_) i2c_del_master_bus(bus_);
}

esp_err_t Mpu6050::write_reg(uint8_t reg, uint8_t val) {
    const uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev_, buf, sizeof(buf), 50);
}

esp_err_t Mpu6050::read_regs(uint8_t reg, uint8_t* buf, size_t len) {
    return i2c_master_transmit_receive(dev_, &reg, 1, buf, len, 50);
}

esp_err_t Mpu6050::init() {
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = config::kI2cSdaPin;
    bus_cfg.scl_io_num = config::kI2cSclPin;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_));

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = config::kMpu6050Addr;
    dev_cfg.scl_speed_hz = config::kI2cFreqHz;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_, &dev_cfg, &dev_));

    uint8_t whoami = 0;
    esp_err_t err = read_regs(kRegWhoAmI, &whoami, 1);
    if (err != ESP_OK) return err;
    ESP_LOGI(kTag, "WHO_AM_I = 0x%02X", whoami);

    ESP_ERROR_CHECK(write_reg(kRegPwrMgmt1, 0x01));   // Wake, PLL with X gyro ref
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_ERROR_CHECK(write_reg(kRegConfig, 0x01));     // DLPF ~184 Hz (1 kHz gyro rate)
    ESP_ERROR_CHECK(write_reg(kRegSmplrtDiv, 0x00));  // 1 kHz sample rate
    ESP_ERROR_CHECK(write_reg(kRegGyroConfig, 0x08)); // +-500 dps
    ESP_ERROR_CHECK(write_reg(kRegAccelConfig, 0x08));// +-4 g
    return ESP_OK;
}

esp_err_t Mpu6050::calibrate(int samples) {
    ESP_LOGI(kTag, "Calibrating gyro (%d samples) - keep drone still...", samples);
    float sum[3] = {0.0f, 0.0f, 0.0f};
    ImuSample s{};
    for (int i = 0; i < samples; ++i) {
        esp_err_t err = read(s);
        if (err != ESP_OK) return err;
        for (int k = 0; k < 3; ++k) sum[k] += s.gyro_rad_s[k];
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    for (int k = 0; k < 3; ++k) gyro_bias_[k] = sum[k] / static_cast<float>(samples);
    ESP_LOGI(kTag, "Gyro bias (rad/s): [%.4f, %.4f, %.4f]", gyro_bias_[0], gyro_bias_[1], gyro_bias_[2]);
    return ESP_OK;
}

esp_err_t Mpu6050::read(ImuSample& out) {
    uint8_t raw[14]{};
    esp_err_t err = read_regs(kRegAccelXoutH, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    auto s16 = [&](int idx) -> int16_t {
        return static_cast<int16_t>((raw[idx] << 8) | raw[idx + 1]);
    };

    out.accel_g[0] = static_cast<float>(s16(0)) / kAccelLsbPerG;
    out.accel_g[1] = static_cast<float>(s16(2)) / kAccelLsbPerG;
    out.accel_g[2] = static_cast<float>(s16(4)) / kAccelLsbPerG;

    out.gyro_rad_s[0] = (static_cast<float>(s16(8)) / kGyroLsbPerDegS) * kDegToRad - gyro_bias_[0];
    out.gyro_rad_s[1] = (static_cast<float>(s16(10)) / kGyroLsbPerDegS) * kDegToRad - gyro_bias_[1];
    out.gyro_rad_s[2] = (static_cast<float>(s16(12)) / kGyroLsbPerDegS) * kDegToRad - gyro_bias_[2];
    return ESP_OK;
}

}  // namespace fc
