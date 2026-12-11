#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

struct MPUData {
    float accel_x = 0.0f;
    float accel_y = 0.0f;
    float accel_z = 0.0f;
    float gyro_dps_x = 0.0f;
    float gyro_dps_y = 0.0f;
    float gyro_dps_z = 0.0f;
    float rol = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    uint64_t timestamp_us = 0;
};

struct ImuSpiSample {
    float ax_g = 0.0f;
    float ay_g = 0.0f;
    float az_g = 0.0f;
    float gx_dps = 0.0f;
    float gy_dps = 0.0f;
    float gz_dps = 0.0f;
    float temp_c = 0.0f;
    uint32_t timestamp_ms = 0;
};

struct MPUConfig {
    spi_host_device_t host = SPI2_HOST;
    gpio_num_t mosi_pin = GPIO_NUM_11;
    gpio_num_t miso_pin = GPIO_NUM_13;
    gpio_num_t sclk_pin = GPIO_NUM_12;
    gpio_num_t cs_pin = GPIO_NUM_10;
    int clock_hz = 4000000; // 4 MHz
    uint32_t period_ms = 20;
};

class KalmanFilter
{
private:
    float Q = 0.03f;  // process noise - respons cepat tanpa lag berlebih untuk term D
    float R = 0.02f;  // measurement noise - redam noise gyro frekuensi tinggi
    float X = 0;     // estimasi nilai saat ini
    float P = 1;     // estimasi ketidakpastian (error covariance)
    float K = 0;     // Kalman gain

public:
    void reset(float init_x = 0.0f, float init_p = 1.0f) {
        X = init_x;
        P = init_p;
        K = 0.0f;
    }

    float update(float measurement)
    {
        // Predict
        P += Q;

        // Update
        K = P / (P + R);
        X = X + K * (measurement - X);
        P = (1 - K) * P;

        return X;
    }
};

class MPU {
    public: 
        explicit MPU(const MPUConfig &cfg);
        ~MPU();

        SemaphoreHandle_t data_mutex_ = nullptr;
        MPU(const MPU &) = delete;
        MPU &operator=(const MPU &) = delete;

        bool calibrateGyro(size_t num_samples = 200, uint32_t delay_ms = 10);
        bool init();
        void taskLoop();
        bool getData(MPUData &out, TickType_t timeout = pdMS_TO_TICKS(50));

    private:
        float gyro_bias_x_ = 0.0f;
        float gyro_bias_y_ = 0.0f;
        float gyro_bias_z_ = 0.0f;
        float gyro_yaw_deadband_dps_ = 0.25f;

        KalmanFilter kf_gydps_x;
        KalmanFilter kf_gydps_y;
        KalmanFilter kf_gydps_z;
        uint64_t last_time_us_ = 0;
        bool calc_angel_init = 0;

        static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
        static constexpr uint8_t REG_USER_CTRL = 0x6A;
        static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
        static constexpr uint8_t REG_WHO_AM_I = 0x75;
        static constexpr uint8_t SPI_READ_FLAG = 0x80;
        
        bool writeReg(uint8_t reg, uint8_t val);
        bool readRegsDma(uint8_t reg, uint8_t *rx_out, size_t len);
        bool readImu(ImuSpiSample &sample);
        void computeAngle(float ax_g, float ay_g, float az_g, float gx_dps, float gy_dps, float gz_dps, uint64_t now_us);
        
        MPUData data;
        MPUConfig cfg_;
        spi_device_handle_t spi_dev_ = nullptr;
        uint8_t *dma_tx_buf_ = nullptr;
        uint8_t *dma_rx_buf_ = nullptr;
        bool bus_initialized_ = false;

};