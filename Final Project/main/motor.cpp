#include "./include/motor.hpp"
#include <algorithm>
#include <cmath>
#include "esp_log.h"
#include "esp_timer.h"

namespace {
constexpr const char *TAG = "Motor";
}

Motor::Motor(const MotorConfig &cfg) : cfg_(cfg) {}

Motor::~Motor() {
    stop(false);

    if (pcnt_chan_a_ != nullptr) {
        pcnt_del_channel(pcnt_chan_a_);
    }
    if (pcnt_chan_b_ != nullptr) {
        pcnt_del_channel(pcnt_chan_b_);
    }
    if (pcnt_unit_ != nullptr) {
        pcnt_unit_disable(pcnt_unit_);
        pcnt_del_unit(pcnt_unit_);
    }
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
}

bool Motor::initPwm() {
    gpio_config_t dir_cfg{};
    dir_cfg.pin_bit_mask = (1ULL << cfg_.in1_pin) | (1ULL << cfg_.in2_pin);
    dir_cfg.mode = GPIO_MODE_OUTPUT;
    dir_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    dir_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    dir_cfg.intr_type = GPIO_INTR_DISABLE;

    esp_err_t err = gpio_config(&dir_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal konfigurasi pin IN1/IN2: %s", esp_err_to_name(err));
        return false;
    }

    gpio_set_level(cfg_.in1_pin, 0);
    gpio_set_level(cfg_.in2_pin, 0);

    ledc_timer_config_t timer_cfg{};
    timer_cfg.speed_mode = cfg_.pwm_mode;
    timer_cfg.timer_num = cfg_.pwm_timer;
    timer_cfg.duty_resolution = cfg_.pwm_duty_res;
    timer_cfg.freq_hz = cfg_.pwm_freq_hz;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;

    err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal konfigurasi LEDC timer: %s", esp_err_to_name(err));
        return false;
    }

    ledc_channel_config_t ch_cfg{};
    ch_cfg.speed_mode = cfg_.pwm_mode;
    ch_cfg.channel = cfg_.pwm_channel;
    ch_cfg.timer_sel = cfg_.pwm_timer;
    ch_cfg.gpio_num = cfg_.ena_pwm_pin;
    ch_cfg.duty = 0;
    ch_cfg.hpoint = 0;

    err = ledc_channel_config(&ch_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal konfigurasi LEDC channel: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

bool Motor::initPcnt() {
    pcnt_unit_config_t unit_cfg{};
    unit_cfg.high_limit = 32767;
    unit_cfg.low_limit = -32768;
    unit_cfg.flags.accum_count = true;

    esp_err_t err = pcnt_new_unit(&unit_cfg, &pcnt_unit_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal membuat PCNT unit: %s", esp_err_to_name(err));
        return false;
    }

    pcnt_glitch_filter_config_t filter_cfg{};
    filter_cfg.max_glitch_ns = 1000;
    err = pcnt_unit_set_glitch_filter(pcnt_unit_, &filter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal mengatur glitch filter PCNT: %s", esp_err_to_name(err));
        return false;
    }

    pcnt_chan_config_t chan_a_cfg{};
    chan_a_cfg.edge_gpio_num = cfg_.enc_a_pin;
    chan_a_cfg.level_gpio_num = cfg_.enc_b_pin;

    err = pcnt_new_channel(pcnt_unit_, &chan_a_cfg, &pcnt_chan_a_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal membuat PCNT channel A: %s", esp_err_to_name(err));
        return false;
    }

    err = pcnt_channel_set_edge_action(
        pcnt_chan_a_,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE
    );
    if (err != ESP_OK) {
        return false;
    }

    err = pcnt_channel_set_level_action(
        pcnt_chan_a_,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE
    );
    if (err != ESP_OK) {
        return false;
    }

    pcnt_chan_config_t chan_b_cfg{};
    chan_b_cfg.edge_gpio_num = cfg_.enc_b_pin;
    chan_b_cfg.level_gpio_num = cfg_.enc_a_pin;

    err = pcnt_new_channel(pcnt_unit_, &chan_b_cfg, &pcnt_chan_b_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal membuat PCNT channel B: %s", esp_err_to_name(err));
        return false;
    }

    err = pcnt_channel_set_edge_action(
        pcnt_chan_b_,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE
    );
    if (err != ESP_OK) {
        return false;
    }

    err = pcnt_channel_set_level_action(
        pcnt_chan_b_,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE
    );
    if (err != ESP_OK) {
        return false;
    }

    // Bias jalur A/B jika output encoder open-collector atau kabel terlepas.
    err = gpio_pullup_en(cfg_.enc_a_pin);
    if (err == ESP_OK) {
        err = gpio_pullup_en(cfg_.enc_b_pin);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(pcnt_unit_, unit_cfg.high_limit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(pcnt_unit_, unit_cfg.low_limit);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal konfigurasi input/limit encoder: %s", esp_err_to_name(err));
        return false;
    }

    err = pcnt_unit_enable(pcnt_unit_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal enable PCNT unit: %s", esp_err_to_name(err));
        return false;
    }

    err = pcnt_unit_clear_count(pcnt_unit_);
    if (err != ESP_OK) {
        return false;
    }

    err = pcnt_unit_start(pcnt_unit_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal start PCNT unit: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

bool Motor::init() {
    mutex_ = xSemaphoreCreateMutex();
    if (mutex_ == nullptr) {
        ESP_LOGE(TAG, "Gagal membuat mutex motor");
        return false;
    }

    if (!initPwm() || !initPcnt()) {
        return false;
    }

    last_update_us_ = esp_timer_get_time();
    initialized_ = true;
    ESP_LOGI(TAG, "Motor JGA25 + L298N PID siap (raw pulses/sec)");
    return true;
}

void Motor::applyHwOutput(float speed) {
    float clamped = std::clamp(speed, -1.0f, 1.0f);
    if (cfg_.invert_direction) {
        clamped = -clamped;
    }

    const float mag = std::fabs(clamped);
    const uint32_t max_duty = (1U << static_cast<uint32_t>(cfg_.pwm_duty_res)) - 1U;
    const uint32_t duty = static_cast<uint32_t>(mag * static_cast<float>(max_duty));

    if (mag < 0.001f || duty == 0) {
        gpio_set_level(cfg_.in1_pin, 0);
        gpio_set_level(cfg_.in2_pin, 0);
        ledc_set_duty(cfg_.pwm_mode, cfg_.pwm_channel, 0);
        ledc_update_duty(cfg_.pwm_mode, cfg_.pwm_channel);
        return;
    }

    if (clamped > 0.0f) {
        gpio_set_level(cfg_.in1_pin, 1);
        gpio_set_level(cfg_.in2_pin, 0);
    } else {
        gpio_set_level(cfg_.in1_pin, 0);
        gpio_set_level(cfg_.in2_pin, 1);
    }

    ledc_set_duty(cfg_.pwm_mode, cfg_.pwm_channel, duty);
    ledc_update_duty(cfg_.pwm_mode, cfg_.pwm_channel);
}

void Motor::setTargetPulsesPerSec(float target_pps) {
    if (!initialized_) {
        return;
    }

    const bool is_zero = std::fabs(target_pps) < 0.001f;

    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        target_pps_ = target_pps;
        pid_enabled_ = true;
        if (is_zero) {
            integral_ = 0.0f;
            cmd_speed_ = 0.0f;
            state_.command_speed = 0.0f;
        }
        state_.target_pps = target_pps_;
        xSemaphoreGive(mutex_);
    }

    if (is_zero) {
        applyHwOutput(0.0f);
    }
}

void Motor::setPidGains(float kp, float ki, float kd, float integral_limit) {
    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        cfg_.pid.kp = kp;
        cfg_.pid.ki = ki;
        cfg_.pid.kd = kd;
        cfg_.pid.integral_limit = std::fabs(integral_limit);
        xSemaphoreGive(mutex_);
    }
}

void Motor::resetPid() {
    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        integral_ = 0.0f;
        prev_target_pps_ = 0.0f;
        filtered_meas_pps_ = 0.0f;
        prev_meas_pps_ = 0.0f;
        pid_first_run_ = true;
        xSemaphoreGive(mutex_);
    }
}

bool Motor::setSpeed(float speed) {
    if (!initialized_) {
        return false;
    }

    const float clamped = std::clamp(speed, -1.0f, 1.0f);
    applyHwOutput(clamped);

    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        pid_enabled_ = false;
        cmd_speed_ = clamped;
        state_.command_speed = clamped;
        xSemaphoreGive(mutex_);
    }
    return true;
}

void Motor::stop(bool brake) {
    if (brake) {
        gpio_set_level(cfg_.in1_pin, 1);
        gpio_set_level(cfg_.in2_pin, 1);
        const uint32_t max_duty = (1U << static_cast<uint32_t>(cfg_.pwm_duty_res)) - 1U;
        ledc_set_duty(cfg_.pwm_mode, cfg_.pwm_channel, max_duty);
        ledc_update_duty(cfg_.pwm_mode, cfg_.pwm_channel);
    } else {
        gpio_set_level(cfg_.in1_pin, 0);
        gpio_set_level(cfg_.in2_pin, 0);
        ledc_set_duty(cfg_.pwm_mode, cfg_.pwm_channel, 0);
        ledc_update_duty(cfg_.pwm_mode, cfg_.pwm_channel);
    }

    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        pid_enabled_ = false;
        target_pps_ = 0.0f;
        prev_target_pps_ = 0.0f;
        integral_ = 0.0f;
        filtered_meas_pps_ = 0.0f;
        prev_meas_pps_ = 0.0f;
        pid_first_run_ = true;
        cmd_speed_ = 0.0f;
        state_.target_pps = 0.0f;
        state_.command_speed = 0.0f;
        xSemaphoreGive(mutex_);
    }
}

MotorEncoderData Motor::updatePid() {
    MotorEncoderData snap{};
    if (!initialized_ || pcnt_unit_ == nullptr) {
        return snap;
    }

    int count = 0;
    const esp_err_t err = pcnt_unit_get_count(pcnt_unit_, &count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal baca encoder: %s", esp_err_to_name(err));
        return snap;
    }
    const int32_t raw_delta = static_cast<int32_t>(static_cast<uint32_t>(count) -
                                                   static_cast<uint32_t>(last_encoder_count_));
    last_encoder_count_ = count;
    const int32_t delta = cfg_.invert_encoder ? -raw_delta : raw_delta;

    const uint64_t now_us = esp_timer_get_time();
    float dt_s = static_cast<float>(now_us - last_update_us_) / 1000000.0f;
    last_update_us_ = now_us;

    if (dt_s <= 0.0f || dt_s > 0.5f) {
        dt_s = 0.02f;
    }

    const float meas_pps = static_cast<float>(delta) / dt_s;

    float target = 0.0f;
    float out_speed = 0.0f;
    bool enabled = false;

    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        enabled = pid_enabled_;
        target = target_pps_;

        if (enabled) {
            // Redam kuantisasi pulsa encoder pada periode sampling singkat (10 ms)
            filtered_meas_pps_ += 0.35f * (meas_pps - filtered_meas_pps_);
            if (std::fabs(target) < 15.0f) {
                integral_ = 0.0f;
                out_speed = 0.0f;
            } else {
                // Reset integral saat target berbalik arah agar tidak ada lag dari arah sebelumnya
                if ((target > 0.0f && prev_target_pps_ < 0.0f) ||
                    (target < 0.0f && prev_target_pps_ > 0.0f)) {
                    integral_ = 0.0f;
                }
                const float error = target - filtered_meas_pps_;

                integral_ += cfg_.pid.ki * error * dt_s;
                integral_ = std::clamp(integral_, -cfg_.pid.integral_limit, cfg_.pid.integral_limit);

                float d_term = 0.0f;
                if (!pid_first_run_) {
                    const float d_meas = (filtered_meas_pps_ - prev_meas_pps_) / dt_s;
                    d_term = -cfg_.pid.kd * d_meas;
                }
                pid_first_run_ = false;

                // Feedforward deadband untuk L298N + gearbox JGA25 (~0.45 duty),
                // dikurangi halus saat roda sudah lebih cepat dari target agar bisa mengerem.
                const float signed_err = (target > 0.0f) ? error : -error;
                const float ff_scale = std::clamp(1.0f + signed_err / 150.0f, 0.0f, 1.0f);
                const float ff_term = std::copysign(0.45f * ff_scale, target);
                const float p_term = cfg_.pid.kp * error;
                const float i_term = integral_;
                const float out_lim = std::clamp(cfg_.pid.output_limit, 0.0f, 1.0f);

                out_speed = std::clamp(ff_term + p_term + i_term + d_term, -out_lim, out_lim);
            }
            prev_target_pps_ = target;
            prev_meas_pps_ = filtered_meas_pps_;
            cmd_speed_ = out_speed;
        } else {
            filtered_meas_pps_ = meas_pps;
            out_speed = cmd_speed_;
        }

        state_.total_pulses += delta;
        state_.delta_pulses = delta;
        state_.measured_pps = meas_pps;
        state_.target_pps = target;
        state_.command_speed = cmd_speed_;
        state_.timestamp_us = now_us;

        snap = state_;
        xSemaphoreGive(mutex_);
    }

    if (enabled) {
        applyHwOutput(out_speed);
    }

    return snap;
}

MotorEncoderData Motor::updateEncoder() {
    MotorEncoderData snap{};
    if (!initialized_ || pcnt_unit_ == nullptr) {
        return snap;
    }

    int count = 0;
    const esp_err_t err = pcnt_unit_get_count(pcnt_unit_, &count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal baca encoder: %s", esp_err_to_name(err));
        return snap;
    }
    const int32_t raw_delta = static_cast<int32_t>(static_cast<uint32_t>(count) -
                                                   static_cast<uint32_t>(last_encoder_count_));
    last_encoder_count_ = count;
    const int32_t delta = cfg_.invert_encoder ? -raw_delta : raw_delta;

    const uint64_t now_us = esp_timer_get_time();
    float dt_s = static_cast<float>(now_us - last_update_us_) / 1000000.0f;
    last_update_us_ = now_us;

    if (dt_s <= 0.0f || dt_s > 0.5f) {
        dt_s = 0.02f;
    }

    const float meas_pps = static_cast<float>(delta) / dt_s;

    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        state_.total_pulses += delta;
        state_.delta_pulses = delta;
        state_.measured_pps = meas_pps;
        state_.command_speed = cmd_speed_;
        state_.timestamp_us = now_us;

        snap = state_;
        xSemaphoreGive(mutex_);
    }

    return snap;
}

bool Motor::getEncoderData(MotorEncoderData &out, TickType_t timeout) {
    if (!initialized_ || mutex_ == nullptr) {
        return false;
    }
    if (xSemaphoreTake(mutex_, timeout) != pdTRUE) {
        return false;
    }
    out = state_;
    xSemaphoreGive(mutex_);
    return true;
}

void Motor::resetPulses() {
    if (!initialized_) {
        return;
    }
    if (pcnt_unit_ != nullptr) {
        if (pcnt_unit_clear_count(pcnt_unit_) != ESP_OK) {
            return;
        }
        last_encoder_count_ = 0;
    }
    if (mutex_ != nullptr && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        state_.total_pulses = 0;
        state_.delta_pulses = 0;
        state_.measured_pps = 0.0f;
        xSemaphoreGive(mutex_);
    }
}