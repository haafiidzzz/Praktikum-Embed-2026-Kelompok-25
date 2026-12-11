#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

struct PidConfig {
    float kp = 0.001f;
    float ki = 0.005f;
    float kd = 0.0f;
    float integral_limit = 0.5f; // Batas anti-windup (dalam satuan output PWM norm -1..1)
    float output_limit = 1.0f;   // Batas output PWM norm (0..1)
};

struct MotorConfig {
    // Pin driver L298N
    gpio_num_t in1_pin = GPIO_NUM_4;
    gpio_num_t in2_pin = GPIO_NUM_5;
    gpio_num_t ena_pwm_pin = GPIO_NUM_6;

    // Pin encoder kuadratur JGA25
    gpio_num_t enc_a_pin = GPIO_NUM_7;
    gpio_num_t enc_b_pin = GPIO_NUM_8;

    // Konfigurasi PWM LEDC
    ledc_mode_t pwm_mode = LEDC_LOW_SPEED_MODE;
    ledc_timer_t pwm_timer = LEDC_TIMER_0;
    ledc_channel_t pwm_channel = LEDC_CHANNEL_0;
    uint32_t pwm_freq_hz = 20000;
    ledc_timer_bit_t pwm_duty_res = LEDC_TIMER_10_BIT;

    bool invert_direction = false; // Polaritas output motor
    bool invert_encoder = false;   // Balik jika cmd positif menghasilkan count negatif
    PidConfig pid{};
};

struct MotorEncoderData {
    int64_t total_pulses = 0;   // Akumulasi pulsa sejak init/reset
    int32_t delta_pulses = 0;   // Selisih pulsa pada update terakhir
    float measured_pps = 0.0f;  // Kecepatan encoder terukur (raw pulses/sec)
    float target_pps = 0.0f;    // Target kecepatan encoder (raw pulses/sec)
    float command_speed = 0.0f; // Output PWM ternormalisasi (-1.0 .. +1.0)
    uint64_t timestamp_us = 0;
};

class Motor {
public:
    explicit Motor(const MotorConfig &cfg);
    ~Motor();

    Motor(const Motor &) = delete;
    Motor &operator=(const Motor &) = delete;

    bool init();

    // Kirim target kecepatan encoder mentah (pulses/sec), negatif = arah sebaliknya
    void setTargetPulsesPerSec(float target_pps);

    // Atur gain PID secara dinamis saat runtime
    void setPidGains(float kp, float ki, float kd, float integral_limit = 0.5f);
    void resetPid();

    // Mode open-loop langsung (-1.0 .. +1.0) jika dibutuhkan
    bool setSpeed(float speed);
    void stop(bool brake = false);

    // Jalankan 1 siklus baca encoder + hitung PID + apply PWM
    MotorEncoderData updatePid();

    // Baca encoder mentah saja tanpa mengubah setpoint/PID
    MotorEncoderData updateEncoder();

    bool getEncoderData(MotorEncoderData &out, TickType_t timeout = pdMS_TO_TICKS(50));
    void resetPulses();

private:
    bool initPwm();
    bool initPcnt();
    void applyHwOutput(float speed);

    MotorConfig cfg_;
    pcnt_unit_handle_t pcnt_unit_ = nullptr;
    pcnt_channel_handle_t pcnt_chan_a_ = nullptr;
    pcnt_channel_handle_t pcnt_chan_b_ = nullptr;

    SemaphoreHandle_t mutex_ = nullptr;
    MotorEncoderData state_{};

    // State PID & kontrol
    bool pid_enabled_ = true;
    float target_pps_ = 0.0f;
    float prev_target_pps_ = 0.0f;
    float integral_ = 0.0f;
    float filtered_meas_pps_ = 0.0f;
    float prev_meas_pps_ = 0.0f;
    bool pid_first_run_ = true;
    float cmd_speed_ = 0.0f;
    int last_encoder_count_ = 0;
    uint64_t last_update_us_ = 0;
    bool initialized_ = false;
};