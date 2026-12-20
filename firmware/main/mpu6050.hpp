#pragma once

#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace fc {

struct ImuSample {
    float accel_g[3]{};     // X, Y, Z in g
    float gyro_rad_s[3]{};  // X, Y, Z in rad/s
};

class Mpu6050 {
public:
    Mpu6050() = default;
    ~Mpu6050();

    esp_err_t init();
    esp_err_t calibrate(int samples = 500);
    esp_err_t read(ImuSample& out);

private:
    esp_err_t write_reg(uint8_t reg, uint8_t val);
    esp_err_t read_regs(uint8_t reg, uint8_t* buf, size_t len);

    i2c_master_bus_handle_t bus_{nullptr};
    i2c_master_dev_handle_t dev_{nullptr};
    float gyro_bias_[3]{0.0f, 0.0f, 0.0f};
};

}  // namespace fc
