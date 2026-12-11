#include "./include/mpu.hpp"
#include <cstring>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cmath>

namespace {
constexpr const char *TAG = "MPU";
constexpr size_t DMA_BUF_LEN = 32;
constexpr float ACCEL_LSB_PER_G = 16384.0f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
}

MPU::MPU(const MPUConfig &cfg) : cfg_(cfg) {}
MPU::~MPU() {
    if (dma_tx_buf_ != nullptr) {
        free(dma_tx_buf_);
    }
    if (dma_rx_buf_ != nullptr) {
        free(dma_rx_buf_);
    }
    if (spi_dev_ != nullptr) {
        spi_bus_remove_device(spi_dev_);
    }
    if (bus_initialized_) {
        spi_bus_free(cfg_.host);
    }

    if (data_mutex_ != nullptr) {
        vSemaphoreDelete(data_mutex_);
        data_mutex_ = nullptr;
    }
}

bool MPU::init() {
    dma_tx_buf_ = static_cast<uint8_t *>(heap_caps_malloc(DMA_BUF_LEN, MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
    dma_rx_buf_ = static_cast<uint8_t *>(heap_caps_malloc(DMA_BUF_LEN, MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
    if (dma_tx_buf_ == nullptr || dma_rx_buf_ == nullptr){
        ESP_LOGE(TAG, "Gagal alokasi buffer DMA");
        return false;
    }

    spi_bus_config_t bus_cfg{};
    bus_cfg.mosi_io_num = cfg_.mosi_pin;
    bus_cfg.miso_io_num = cfg_.miso_pin;
    bus_cfg.sclk_io_num = cfg_.sclk_pin;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = DMA_BUF_LEN;

    esp_err_t err = spi_bus_initialize(cfg_.host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize gagal: %s", esp_err_to_name(err));
        return false;
    }
    bus_initialized_ = true;

    spi_device_interface_config_t dev_cfg{};
    dev_cfg.clock_speed_hz = cfg_.clock_hz;
    dev_cfg.mode = 3; // CPOL=1, CPHA=1
    dev_cfg.spics_io_num = cfg_.cs_pin;
    dev_cfg.queue_size = 4;

    err = spi_bus_add_device(cfg_.host, &dev_cfg, &spi_dev_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device gagal: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t who = 0;
    if (!readRegsDma(REG_WHO_AM_I, &who, 1)) {
        ESP_LOGE(TAG, "Gagal baca WHO_AM_I via SPI DMA");
        return false;
    }
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", who);

    // Nonaktifkan I2C interface pada MPU (disarankan saat pakai SPI) & bangunkan sensor
    if (!writeReg(REG_USER_CTRL, 0x10) || !writeReg(REG_PWR_MGMT_1, 0x01)) {
        ESP_LOGE(TAG, "Gagal konfigurasi awal MPU");
        return false;
    }

    data_mutex_ = xSemaphoreCreateMutex();
    if (data_mutex_ == nullptr) {
        ESP_LOGE(TAG, "Gagal membuat mutex data");
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
    return true;
}

bool MPU::writeReg(uint8_t reg, uint8_t val) {
    if (1 + 1 > DMA_BUF_LEN) {
        return false;
    }
    std::memset(dma_tx_buf_, 0, 2);
    dma_tx_buf_[0] = static_cast<uint8_t>(reg & 0x7F);
    dma_tx_buf_[1] = val;

    spi_transaction_t trans{};
    trans.length = 2 * 8;
    trans.tx_buffer = dma_tx_buf_;
    trans.rx_buffer = nullptr;

    return spi_device_transmit(spi_dev_, &trans) == ESP_OK;
}

bool MPU::readRegsDma(uint8_t reg, uint8_t *rx_out, size_t len) {
    if (len == 0 || (1 + len) > DMA_BUF_LEN) {
        return false;
    }
    std::memset(dma_tx_buf_, 0, 1 + len);
    std::memset(dma_rx_buf_, 0, 1 + len);
    dma_tx_buf_[0] = static_cast<uint8_t>(reg | SPI_READ_FLAG);

    spi_transaction_t trans{};
    trans.length = (1 + len) * 8;
    trans.tx_buffer = dma_tx_buf_;
    trans.rx_buffer = dma_rx_buf_;

    if (spi_device_transmit(spi_dev_, &trans) != ESP_OK) {
        return false;
    }

    std::memcpy(rx_out, &dma_rx_buf_[1], len);
    return true;
}

bool MPU::readImu(ImuSpiSample &sample) {
    uint8_t raw[14] = {0};
    if (!readRegsDma(REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
        return false;
    }

    int16_t ax = static_cast<int16_t>((raw[0] << 8) | raw[1]);
    int16_t ay = static_cast<int16_t>((raw[2] << 8) | raw[3]);
    int16_t az = static_cast<int16_t>((raw[4] << 8) | raw[5]);
    int16_t temp = static_cast<int16_t>((raw[6] << 8) | raw[7]);
    int16_t gx = static_cast<int16_t>((raw[8] << 8) | raw[9]);
    int16_t gy = static_cast<int16_t>((raw[10] << 8) | raw[11]);
    int16_t gz = static_cast<int16_t>((raw[12] << 8) | raw[13]);

    sample.ax_g = static_cast<float>(ax) / ACCEL_LSB_PER_G;
    sample.ay_g = static_cast<float>(ay) / ACCEL_LSB_PER_G;
    sample.az_g = static_cast<float>(az) / ACCEL_LSB_PER_G;
    sample.temp_c = (static_cast<float>(temp) / 333.87f) + 21.0f;
    sample.gx_dps = (static_cast<float>(gx) / GYRO_LSB_PER_DPS) - gyro_bias_x_;
    sample.gy_dps = (static_cast<float>(gy) / GYRO_LSB_PER_DPS) - gyro_bias_y_;
    sample.gz_dps = (static_cast<float>(gz) / GYRO_LSB_PER_DPS) - gyro_bias_z_;
    sample.timestamp_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);

    // compute angel
    if (data_mutex_ != nullptr && xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        constexpr float RAD_TO_DEG = 57.2957795f;
        const float roll_acc_deg = std::atan2(sample.ay_g, sample.az_g) * RAD_TO_DEG;
        const float pitch_acc_deg = std::atan2(-sample.ax_g, std::sqrt(sample.ay_g * sample.ay_g + sample.az_g * sample.az_g)) * RAD_TO_DEG;
        uint64_t now_us = esp_timer_get_time();
        float alpha_ = 0.99f;
        float dt_s;

        if (!calc_angel_init) {
            data.rol = roll_acc_deg;
            data.pitch = pitch_acc_deg;
            data.yaw = 0.0f;
            last_time_us_ = now_us;
            calc_angel_init = true;
        }
        else{
            dt_s = static_cast<float>(now_us - last_time_us_) / 1000000.0f;
            last_time_us_ = now_us;
            data.accel_x = sample.ax_g;
            data.accel_y = sample.ay_g;
            data.accel_z = sample.az_g;

            data.gyro_dps_x = kf_gydps_x.update(sample.gx_dps);
            data.gyro_dps_y = kf_gydps_y.update(sample.gy_dps);
            data.gyro_dps_z = kf_gydps_z.update(sample.gz_dps);

            if (dt_s <= 0.0f || dt_s > 0.5f) {
                dt_s = 0.02f;
            }

            const float roll_pred = data.rol + data.gyro_dps_x * dt_s;
            const float pitch_pred = data.pitch + data.gyro_dps_y * dt_s;

            data.rol = alpha_ * roll_pred + (1.0f - alpha_) * roll_acc_deg;
            data.pitch = alpha_ * pitch_pred + (1.0f - alpha_) * pitch_acc_deg;
            const float gz_for_yaw = (std::fabs(data.gyro_dps_z) < gyro_yaw_deadband_dps_) ? 0.0f : data.gyro_dps_z;
            data.yaw += gz_for_yaw * dt_s;
        }
        
        data.timestamp_us = now_us;
        xSemaphoreGive(data_mutex_);
    }

    return true;
}

bool MPU::getData(MPUData &out, TickType_t timeout) {
    if (data_mutex_ == nullptr) {
        return false;
    }
    if (xSemaphoreTake(data_mutex_, timeout) != pdTRUE) {
        return false;
    }
    out = data;
    xSemaphoreGive(data_mutex_);
    return true;
}

void MPU::taskLoop(){
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(cfg_.period_ms);

    while (true) {
        ImuSpiSample sample{};
        readImu(sample);
        vTaskDelayUntil(&last_wake, period);
    }
}

bool MPU::calibrateGyro(size_t num_samples, uint32_t delay_ms) {
    if (num_samples == 0 || spi_dev_ == nullptr) {
        return false;
    }

    double sum_gx = 0.0;
    double sum_gy = 0.0;
    double sum_gz = 0.0;
    size_t valid_samples = 0;

    ESP_LOGI(TAG, "Kalibrasi bias gyro (%u sampel), pastikan sensor diam...",
             static_cast<unsigned>(num_samples));

    for (size_t i = 0; i < num_samples; ++i) {
        ImuSpiSample s{};
        if (readImu(s)) {
            sum_gx += s.gx_dps;
            sum_gy += s.gy_dps;
            sum_gz += s.gz_dps;
            ++valid_samples;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    if (valid_samples == 0) {
        ESP_LOGE(TAG, "Kalibrasi gyro gagal: tidak ada sampel valid");
        return false;
    }

    gyro_bias_x_ = static_cast<float>(sum_gx / static_cast<double>(valid_samples));
    gyro_bias_y_ = static_cast<float>(sum_gy / static_cast<double>(valid_samples));
    gyro_bias_z_ = static_cast<float>(sum_gz / static_cast<double>(valid_samples));

    // Reset filter & status sudut setelah kalibrasi
    kf_gydps_x.reset();
    kf_gydps_y.reset();
    kf_gydps_z.reset();
    calc_angel_init = false;

    if (data_mutex_ != nullptr && xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        data.yaw = 0.0f;
        data.timestamp_us = 0;
        xSemaphoreGive(data_mutex_);
    }

    ESP_LOGI(TAG, "Bias gyro terkalibrasi [dps]: X=%.3f, Y=%.3f, Z=%.3f",
             gyro_bias_x_, gyro_bias_y_, gyro_bias_z_);
    return true;
}
