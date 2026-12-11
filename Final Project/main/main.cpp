#include "include/robot_web.hpp"
#include <algorithm>
#include <cmath>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "include/mpu.hpp"
#include "include/motor.hpp"
#include "esp_log.h"
#include "led_strip.h"

namespace {
constexpr const char *TAG = "main";
enum class Mode { Diagnostics, MotorBench, Threshold, Balance };
constexpr Mode MODE = Mode::Balance;
// Aktifkan hanya setelah tes PD + kompensasi lulus.
constexpr bool ENABLE_WHEEL_FEEDBACK = true;
constexpr bool USE_PITCH = false; // false jika kemiringan depan/belakang dominan di roll
constexpr float UPRIGHT_DEG = 0.25f; // Referensi titik seimbang mekanik (tengah antara -1.0 dan +1.487).
// Isi +1 atau -1 setelah memastikan tiap roda mendorong robot ke arah jatuh
// saat sudut terukur lebih besar dari UPRIGHT_DEG.
constexpr int M1_BALANCE_SIGN = -1;
constexpr int M2_BALANCE_SIGN = 1;
constexpr int ONBOARD_RGB_GPIO = 48;
}

#define MOTOR1_ENA_PIN GPIO_NUM_4;
#define MOTOR1_IN1_PIN GPIO_NUM_5;
#define MOTOR1_IN2_PIN GPIO_NUM_6;
#define MOTOR2_IN1_PIN GPIO_NUM_7;
#define MOTOR2_IN2_PIN GPIO_NUM_15;
#define MOTOR2_ENA_PIN GPIO_NUM_16;

#define MOTOR1_ENCA_PIN GPIO_NUM_17;
#define MOTOR1_ENCB_PIN GPIO_NUM_18;
#define MOTOR2_ENCA_PIN GPIO_NUM_8;
#define MOTOR2_ENCB_PIN GPIO_NUM_9;

static MPU mpu([] {
    MPUConfig cfg{};
    cfg.mosi_pin = GPIO_NUM_35;
    cfg.miso_pin = GPIO_NUM_37;
    cfg.sclk_pin = GPIO_NUM_36;
    cfg.cs_pin = GPIO_NUM_39;
    cfg.period_ms = 10;
    return cfg;
}());
static MotorConfig motor_cfg_1 = [] {
    MotorConfig cfg{};
    cfg.in1_pin = MOTOR1_IN1_PIN;
    cfg.in2_pin = MOTOR1_IN2_PIN;
    cfg.ena_pwm_pin = MOTOR1_ENA_PIN;
    cfg.enc_a_pin = MOTOR1_ENCA_PIN;
    cfg.enc_b_pin = MOTOR1_ENCB_PIN;
    cfg.pwm_timer = LEDC_TIMER_0;
    cfg.pwm_channel = LEDC_CHANNEL_0;
    cfg.pid = {0.0009f, 0.0040f, 0.0000f, 0.30f, 0.95f}; // Tuning halus M1 + FF
    return cfg;
}();
static MotorConfig motor_cfg_2 = [] {
    MotorConfig cfg{};
    cfg.in1_pin = MOTOR2_IN1_PIN;
    cfg.in2_pin = MOTOR2_IN2_PIN;
    cfg.ena_pwm_pin = MOTOR2_ENA_PIN;
    cfg.enc_a_pin = MOTOR2_ENCA_PIN;
    cfg.enc_b_pin = MOTOR2_ENCB_PIN;
    cfg.pwm_timer = LEDC_TIMER_1;
    cfg.pwm_channel = LEDC_CHANNEL_1;
    cfg.pid = {0.0009f, 0.0040f, 0.0000f, 0.30f, 0.95f}; // Tuning halus M2 + FF
    return cfg;
}();

static Motor motor1(motor_cfg_1);
static Motor motor2(motor_cfg_2);

void on_board_LED_strip_set(uint8_t red, uint8_t green, uint8_t blue) {
    static led_strip_handle_t strip = nullptr;

    if (strip == nullptr) {
        led_strip_config_t strip_config{};
        strip_config.strip_gpio_num = ONBOARD_RGB_GPIO;
        strip_config.max_leds = 1;
        strip_config.led_model = LED_MODEL_WS2812;
        strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
        strip_config.flags.invert_out = false;

        led_strip_rmt_config_t rmt_config{};
        rmt_config.clk_src = RMT_CLK_SRC_DEFAULT;
        rmt_config.resolution_hz = 10 * 1000 * 1000; // 10 MHz
        rmt_config.mem_block_symbols = 0;
        rmt_config.flags.with_dma = false;

        ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &strip));
    }

    ESP_ERROR_CHECK(led_strip_set_pixel(strip, 0, red, green, blue));
    ESP_ERROR_CHECK(led_strip_refresh(strip));
    ESP_LOGI(TAG, "Onboard RGB aktif: R=%u G=%u B=%u", red, green, blue);
}

static void MPU_task(void *arg){
    MPU *mpu = static_cast<MPU *>(arg);
    mpu->taskLoop();
    vTaskDelete(nullptr);
}

static void logMotorData(int id, const MotorEncoderData &data) {
    ESP_LOGI(TAG, "M%d total=%lld delta=%ld target=%.1f pps=%.1f cmd=%+.3f",
             id, static_cast<long long>(data.total_pulses),
             static_cast<long>(data.delta_pulses), data.target_pps, data.measured_pps, data.command_speed);
}

static void runMotorBenchTest() {
    if (!motor1.init() || !motor2.init()) {
        ESP_LOGE(TAG, "Tes motor dibatalkan: inisialisasi gagal");
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(3000));
    Motor *const motors[] = {&motor1, &motor2};
    for (int i = 0; i < 2; ++i) {
        ESP_LOGI(TAG, "Tes PI M%d: target 600 count/s selama 4 detik", i + 1);
        auto window_start = motors[i]->updateEncoder();
        motors[i]->setTargetPulsesPerSec(2000.0f);
        TickType_t wake = xTaskGetTickCount();
        for (int sample = 1; sample <= 200; ++sample) {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
            const auto data = motors[i]->updatePid();
            if (sample % 10 == 0) {
                const auto elapsed_us = data.timestamp_us - window_start.timestamp_us;
                if (elapsed_us > 0) {
                    const float avg_pps = 1000000.0f *
                        (data.total_pulses - window_start.total_pulses) / elapsed_us;
                    ESP_LOGI(TAG, "PI M%d t=%.1fs target=%.0f avg200=%.1f raw=%.1f cmd=%+.3f",
                             i + 1, sample * 0.02f, data.target_pps, avg_pps,
                             data.measured_pps, data.command_speed);
                }
                window_start = data;
            }
            if (data.measured_pps < -100.0f || (sample == 50 && data.total_pulses == 0)) {
                ESP_LOGW(TAG, "Tes M%d dihentikan: cek arah encoder atau motor tidak bergerak", i + 1);
                break;
            }
        }
        motors[i]->stop(false);
    }

    ESP_LOGI(TAG, "PWM mati: putar roda satu per satu untuk cek encoder");
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(250));
        logMotorData(1, motor1.updateEncoder());
        logMotorData(2, motor2.updateEncoder());
    }
}

static void BalanceLoop() {
    constexpr float pwm_limit = 1.0f;
    constexpr float out_pwm_limit = 0.84f; // Aman dari voltage-sag/brownout pada baterai 3S ~10.5V
    constexpr float integral_limit = 0.30f;
    constexpr float max_trim_deg = 2.00f;       // Batas miring untuk pulang ke titik awal
    constexpr float max_ret_pps = 280.0f;
    constexpr float pulses_per_cm = 18.85f;     // 408 cpr / (pi * 6.89 cm)
    constexpr uint64_t timeout_us = 120000;
    const bool enabled = MODE == Mode::Balance &&
                         std::abs(M1_BALANCE_SIGN) == 1 && std::abs(M2_BALANCE_SIGN) == 1;
    if (!enabled) ESP_LOGW(TAG, "Diagnostik: PWM mati; cek sumbu dan polaritas motor");

    // Kurva PWM linear-kontinu: knee=0.09 agar sigap menahan di ±0.5° tanpa bang-bang chatter
    auto smoothPwm = [&](float req, float min_pwm, float knee) -> float {
        constexpr float deadband = 0.004f;
        const float mag = std::fabs(req);
        if (mag < deadband) return 0.0f;
        const float clamped_min = std::clamp(min_pwm, 0.0f, 0.65f);
        float out = 0.0f;
        if (mag < knee) {
            out = clamped_min * (mag / knee); // Slope konstan lembut 0..min_pwm
        } else {
            const float norm = (mag - knee) / (1.0f - knee);
            out = std::min(out_pwm_limit, clamped_min + (out_pwm_limit - clamped_min) * norm);
        }
        return std::copysign(out, req);
    };

    if (enabled) on_board_LED_strip_set(0, 0, 0);
    bool armed = false; // Tunggu sampel IMU valid dan posisi tegak sebelum menyalakan motor.
    uint64_t previous_us = 0;
    uint64_t upright_since_us = 0;
    bool fault = false;
    float lean = 0.0f;
    float integral = 0.0f;
    float pid = 0.0f;
    float out_pwm1 = 0.0f;
    float out_pwm2 = 0.0f;
    float speed_pps = 0.0f;
    float pps1_filt = 0.0f;
    float pps2_filt = 0.0f;
    float yaw_pps = 0.0f;
    float steer_u1 = 0.0f;
    float steer_u2 = 0.0f;
    float turn_i1 = 0.0f;
    float turn_i2 = 0.0f;
    float tilt_trim = 0.0f;
    float target_pos = 0.0f;
    float target_yaw_diff = 0.0f;
    float pos_int = 0.0f;
    float pos_err_pulses = 0.0f;
    float sat_frac = 0.0f;   // 0..1 seberapa dekat PWM ke batas (untuk pushback)
    float last_pps1 = 0.0f;
    float last_pps2 = 0.0f;
    TickType_t wake = xTaskGetTickCount();
    unsigned cycles = 0;
    MotorEncoderData prev1{}, prev2{};
    MotorEncoderData last_m1{}, last_m2{};
    int64_t abs1 = 0, abs2 = 0;
    unsigned saturated = 0, samples = 0;
    // Metrik jitter (jendela 1 detik)
    float jit_prev_pwm = 0.0f, jit_gy2 = 0.0f, flips_ps = 0.0f, gyrms = 0.0f;
    unsigned jit_flips = 0, jit_n = 0;
    while (true) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        MPUData imu{};
        const bool read_ok = mpu.getData(imu, 0);
        const uint64_t now = esp_timer_get_time();
        const auto cmd = webControl();
        if (webConsumeClearFault()) fault = false;
        const bool set_home_now = webConsumeSetHome();
        const auto kp = cmd.kp, ki = cmd.ki, kd = cmd.kd;
        // Tetap balance walaupun Wi-Fi putus; hanya gerak (drive/turn) yang kembali ke 0 saat sinyal putus!
        const bool leased = enabled && !fault && cmd.balance_enabled;
        const bool move_active = now < cmd.move_lease;
        const int drive_cmd = move_active ? cmd.drive : 0;
        const int turn_cmd = move_active ? cmd.turn : 0;
        const float angle = USE_PITCH ? imu.pitch : imu.rol;
        const float rate = USE_PITCH ? imu.gyro_dps_y : imu.gyro_dps_x;
        const float error = angle - cmd.upright;
        const bool fresh = read_ok && imu.timestamp_us != 0 &&
                           now - imu.timestamp_us <= timeout_us &&
                           std::isfinite(error) && std::isfinite(rate);
        const bool new_sample = fresh && imu.timestamp_us > previous_us;
        if (!leased || !fresh || std::fabs(error) > 25.0f ||
            (armed && new_sample && imu.timestamp_us - previous_us > timeout_us)) {
            motor1.stop();
            motor2.stop();
            if (armed) {
                fault = leased;
                armed = false;
                on_board_LED_strip_set(0, 0, 0);
            }
            integral = lean = pid = out_pwm1 = out_pwm2 = sat_frac = 0.0f;
            speed_pps = pps1_filt = pps2_filt = yaw_pps = steer_u1 = steer_u2 = turn_i1 = turn_i2 = tilt_trim = pos_int = pos_err_pulses = 0.0f;
            upright_since_us = 0;
        } else if (new_sample && enabled) {
            if (!armed) {
                if (previous_us == 0 || imu.timestamp_us - previous_us > timeout_us ||
                    std::fabs(error) > 5.0f || std::fabs(rate) > 10.0f) {
                    upright_since_us = 0;
                } else if (upright_since_us == 0) {
                    upright_since_us = imu.timestamp_us;
                } else if (imu.timestamp_us - upright_since_us >= 1000000) {
                    armed = true;
                    motor1.resetPid();
                    motor2.resetPid();
                    const float p1 = static_cast<float>(M1_BALANCE_SIGN * last_m1.total_pulses);
                    const float p2 = static_cast<float>(M2_BALANCE_SIGN * last_m2.total_pulses);
                    target_pos = 0.5f * (p1 + p2);
                    target_yaw_diff = p1 - p2;
                    pos_int = pos_err_pulses = speed_pps = pps1_filt = pps2_filt = yaw_pps = steer_u1 = steer_u2 = turn_i1 = turn_i2 = tilt_trim = 0.0f;
                    on_board_LED_strip_set(0, 32, 0);
                    ESP_LOGI(TAG, "Balance aktif (Direct PWM + Position/Heading Hold, home=%.0f)", target_pos);
                }
            }
            if (armed) {
                const float dt = (imu.timestamp_us - previous_us) * 1e-6f;
                // Pushback: kurangi target kecepatan jika PWM hampir mentok (anti-runaway)
                const float target_speed = cmd.drive_speed * static_cast<float>(drive_cmd) * (1.0f - 0.7f * sat_frac);
                // Respons linear lebih sigap: langsung mulai dari ±120 pps saat tombol baru ditekan
                if (drive_cmd != 0 && lean * static_cast<float>(drive_cmd) < 120.0f) {
                    lean = 120.0f * static_cast<float>(drive_cmd);
                }
                const float accel_rate = std::max(450.0f, cmd.drive_speed * cmd.accel);
                lean += std::clamp(target_speed - lean, -accel_rate * dt, accel_rate * dt);
                const float control_error = error - tilt_trim;
                const float pd = kp * control_error + kd * rate;
                const float next_i = std::clamp(integral + ki * control_error * dt,
                                                -integral_limit, integral_limit);
                // Jangan menambah integral jika perubahan itu memperparah saturasi.
                if ((pd + next_i <= pwm_limit || next_i <= integral) &&
                    (pd + next_i >= -pwm_limit || next_i >= integral)) {
                    integral = next_i;
                }
                ++samples;
                saturated += std::fabs(pd + integral) >= pwm_limit;
                pid = std::clamp(pd + integral, -pwm_limit, pwm_limit);

                // Linear smoothPwm + filter halus PWM (BALANCE SELALU PRIORITAS #1 atas belok!)
                float p1_cmd = 0.0f;
                float p2_cmd = 0.0f;
                {
                    // Satu jalur untuk lurus & belok: steer diferensial (+u roda1, -u roda2) dari loop yaw tertutup.
                    const float bal_scale = std::clamp(1.0f - std::fabs(control_error) / 3.0f, 0.0f, 1.0f);
                    const float max_hr = (turn_cmd != 0) ? 0.30f : 0.24f;
                    const float headroom = std::min(max_hr, pwm_limit - std::fabs(pid)) * bal_scale;
                    const float u1 = std::clamp(steer_u1, -headroom, headroom);
                    const float u2 = std::clamp(steer_u2, -headroom, headroom);
                    p1_cmd = smoothPwm(pid + u1, cmd.min_pwm, cmd.knee);
                    p2_cmd = smoothPwm(pid + u2, cmd.min_pwm, cmd.knee);
                    if (cmd.mk > 0.0f && turn_cmd == 0) {
                        // Model motor saat jalan lurus/diam (kedua roda searah)
                        const float slope = (out_pwm_limit - cmd.min_pwm) / (1.0f - cmd.knee);
                        const float b = std::clamp((std::fabs(speed_pps) - 40.0f) / 160.0f, 0.0f, 1.0f);
                        const float run = std::copysign(cmd.mk, speed_pps) + cmd.kv * speed_pps;
                        p1_cmd = (1.0f - b) * p1_cmd + b * (run + slope * (pid + u1));
                        p2_cmd = (1.0f - b) * p2_cmd + b * (run + slope * (pid + u2));
                    } else {
                        if (p1_cmd * speed_pps > 0.0f) p1_cmd += cmd.bemf * speed_pps;
                        if (p2_cmd * speed_pps > 0.0f) p2_cmd += cmd.bemf * speed_pps;
                    }
                }
                p1_cmd = std::clamp(p1_cmd, -out_pwm_limit, out_pwm_limit);
                p2_cmd = std::clamp(p2_cmd, -out_pwm_limit, out_pwm_limit);
                const float alpha_pwm = cmd.alpha_pwm;
                out_pwm1 += alpha_pwm * (p1_cmd - out_pwm1);
                out_pwm2 += alpha_pwm * (p2_cmd - out_pwm2);
                const float avg_pwm = 0.5f * (out_pwm1 + out_pwm2);
                {
                    constexpr float sat_start = 0.66f;
                    const float pk = std::max(std::fabs(out_pwm1), std::fabs(out_pwm2));
                    const float s_raw = std::clamp((pk - sat_start) / (out_pwm_limit - sat_start), 0.0f, 1.0f);
                    // Naik cepat, turun pelan
                    sat_frac += (s_raw > sat_frac ? 0.30f : 0.03f) * (s_raw - sat_frac);
                }
                if (avg_pwm * jit_prev_pwm < 0.0f) ++jit_flips;
                if (std::fabs(avg_pwm) > 0.02f) jit_prev_pwm = avg_pwm;
                jit_gy2 += rate * rate;
                if (++jit_n >= 100) {
                    flips_ps = static_cast<float>(jit_flips) * 100.0f / jit_n;
                    gyrms = std::sqrt(jit_gy2 / jit_n);
                    jit_flips = jit_n = 0;
                    jit_gy2 = 0.0f;
                }
                motor1.setSpeed(M1_BALANCE_SIGN * out_pwm1);
                motor2.setSpeed(M2_BALANCE_SIGN * out_pwm2);
            }
        }
        if (new_sample) previous_us = imu.timestamp_us;
        ++cycles;
        const auto m1 = motor1.updateEncoder();
        const auto m2 = motor2.updateEncoder();
        last_m1 = m1;
        last_m2 = m2;
        if (set_home_now) {
            const float p1 = static_cast<float>(M1_BALANCE_SIGN * m1.total_pulses);
            const float p2 = static_cast<float>(M2_BALANCE_SIGN * m2.total_pulses);
            target_pos = 0.5f * (p1 + p2);
            target_yaw_diff = p1 - p2;
            pos_int = 0.0f;
            pos_err_pulses = 0.0f;
        }
        abs1 += std::abs(static_cast<int64_t>(m1.delta_pulses));
        abs2 += std::abs(static_cast<int64_t>(m2.delta_pulses));
        if (cycles % 5 == 0) {
            const auto average = [](const MotorEncoderData &cur, const MotorEncoderData &prev) {
                if (prev.timestamp_us == 0 || cur.timestamp_us <= prev.timestamp_us) return 0.0f;
                return 1e6f * (cur.total_pulses - prev.total_pulses) /
                       (cur.timestamp_us - prev.timestamp_us);
            };
            last_pps1 = M1_BALANCE_SIGN * average(m1, prev1);
            last_pps2 = M2_BALANCE_SIGN * average(m2, prev2);
            const bool encoder_ok = prev1.timestamp_us != 0 && prev2.timestamp_us != 0 &&
                m1.timestamp_us > prev1.timestamp_us && m2.timestamp_us > prev2.timestamp_us &&
                m1.timestamp_us - prev1.timestamp_us <= 100000 &&
                m2.timestamp_us - prev2.timestamp_us <= 100000;
            if (armed && encoder_ok) {
                constexpr float dt_outer = 0.05f;
                pps1_filt += 0.40f * (last_pps1 - pps1_filt);
                pps2_filt += 0.40f * (last_pps2 - pps2_filt);
                speed_pps = 0.5f * (pps1_filt + pps2_filt);
                yaw_pps = pps1_filt - pps2_filt;
                const float p1 = static_cast<float>(M1_BALANCE_SIGN * m1.total_pulses);
                const float p2 = static_cast<float>(M2_BALANCE_SIGN * m2.total_pulses);
                const float pos_pulses = 0.5f * (p1 + p2);
                const float yaw_diff = p1 - p2;

                // Kontrol yaw per-roda: poros tengah sejati (v1 = -v2) & respons cepat!
                float raw_u1 = 0.0f;
                float raw_u2 = 0.0f;
                if (turn_cmd != 0) {
                    target_yaw_diff = yaw_diff;
                    const float half_turn = 0.5f * cmd.turn_speed * static_cast<float>(turn_cmd);
                    const float t_w1 = lean + half_turn;
                    const float t_w2 = lean - half_turn;
                    const float e1 = t_w1 - pps1_filt;
                    const float e2 = t_w2 - pps2_filt;
                    (void)e1; (void)e2;
                    // Loop yaw tertutup halus (filter 0.25 & gain lembut untuk hilangkan jitter belok 13 flips/s!)
                    const float yaw_target = cmd.turn_speed * static_cast<float>(turn_cmd);
                    const float e_yaw = yaw_target - yaw_pps;
                    turn_i1 = std::clamp(turn_i1 + 0.00035f * e_yaw * dt_outer, -0.10f, 0.10f);
                    const float u = std::clamp(0.09f * static_cast<float>(turn_cmd) + 0.00022f * e_yaw + turn_i1,
                                               -0.24f, 0.24f);
                    raw_u1 = u;
                    raw_u2 = -u;
                    steer_u1 += 0.25f * (raw_u1 - steer_u1);
                    steer_u2 += 0.25f * (raw_u2 - steer_u2);
                } else {
                    turn_i1 = turn_i2 = 0.0f;
                    // Sinkronisasi roda lurus (clamped yaw_err agar tidak windup setelah gangguan)
                    const float yaw_err = std::clamp(yaw_diff - target_yaw_diff, -80.0f, 80.0f);
                    const float sync = std::clamp(-0.0010f * yaw_err - 0.00012f * yaw_pps, -0.07f, 0.07f);
                    raw_u1 = sync;
                    raw_u2 = -sync;
                    steer_u1 += 0.35f * (raw_u1 - steer_u1);
                    steer_u2 += 0.35f * (raw_u2 - steer_u2);
                }

                float raw_trim = 0.0f;
                if (drive_cmd != 0 || std::fabs(lean) > 10.0f) {
                    target_pos = pos_pulses;
                    pos_int = 0.0f;
                    pos_err_pulses = 0.0f;
                    const float max_drv_trim = std::clamp(cmd.drive_speed * cmd.drv_trim, 1.00f, 2.6f);
                    const float speed_err = speed_pps - lean;
                    raw_trim = (ENABLE_WHEEL_FEEDBACK && cmd.trim_gain > 0.0f)
                        ? std::clamp(-cmd.trim_gain * speed_err, -max_drv_trim, max_drv_trim) : 0.0f;
                } else if (turn_cmd != 0) {
                    // Saat putar di tempat: kunci pusat robot di target_pos (poros tengah!) + redam speed_pps
                    const float pos_err = pos_pulses - target_pos;
                    pos_err_pulses = pos_err;
                    const float ret_speed = (cmd.pos_kp > 0.0f)
                        ? std::clamp(-0.85f * cmd.pos_kp * pos_err, -180.0f, 180.0f) : 0.0f;
                    const float speed_err = speed_pps - ret_speed;
                    raw_trim = (ENABLE_WHEEL_FEEDBACK && cmd.trim_gain > 0.0f)
                        ? std::clamp(-cmd.trim_gain * speed_err, -max_trim_deg, max_trim_deg) : 0.0f;
                } else {
                    const float pos_err = pos_pulses - target_pos;
                    pos_err_pulses = pos_err;
                    float ret_speed = 0.0f;
                    if (cmd.pos_kp > 0.0f) {
                        const float raw_ret = -cmd.pos_kp * pos_err - cmd.pos_ki * pos_int;
                        if (std::fabs(raw_ret) < max_ret_pps || (pos_err * pos_int < 0.0f)) {
                            pos_int = std::clamp(pos_int + pos_err * dt_outer, -650.0f, 650.0f);
                        }
                        ret_speed = std::clamp(-cmd.pos_kp * pos_err - cmd.pos_ki * pos_int,
                                               -max_ret_pps, max_ret_pps);
                    } else {
                        pos_int = 0.0f;
                    }
                    const float speed_err = speed_pps - ret_speed;
                    raw_trim = (ENABLE_WHEEL_FEEDBACK && cmd.trim_gain > 0.0f)
                        ? std::clamp(-cmd.trim_gain * speed_err, -max_trim_deg, max_trim_deg) : 0.0f;
                }
                // Pushback trim: miringkan robot melawan arah gerak saat PWM hampir saturasi
                if (sat_frac > 0.0f && std::fabs(speed_pps) > 60.0f) {
                    raw_trim -= std::copysign(1.5f * sat_frac, speed_pps);
                    raw_trim = std::clamp(raw_trim, -2.6f, 2.6f);
                }
                tilt_trim += 0.28f * (raw_trim - tilt_trim);
            } else {
                speed_pps = pps1_filt = pps2_filt = yaw_pps = steer_u1 = steer_u2 = turn_i1 = turn_i2 = tilt_trim = pos_int = pos_err_pulses = 0.0f;
            }
            if (cycles % 25 == 0) {
                ESP_LOGI(TAG, "imu=%s roll=%.2f err=%+.2f gy=%+.1f armed=%d req=%+.3f pwm1=%+.3f pwm2=%+.3f sat=%u/%u pps1=%+.1f pps2=%+.1f speed=%+.1f trim=%+.3f pos_err=%+.1fcm total1=%lld total2=%lld abs250_1=%lld abs250_2=%lld",
                         fresh ? "OK" : "STALE", imu.rol, error, rate, armed, pid,
                         m1.command_speed, m2.command_speed, saturated, samples,
                         last_pps1, last_pps2, speed_pps, tilt_trim, pos_err_pulses / pulses_per_cm,
                         static_cast<long long>(m1.total_pulses), static_cast<long long>(m2.total_pulses),
                         static_cast<long long>(abs1), static_cast<long long>(abs2));
                abs1 = abs2 = 0;
                saturated = samples = 0;
            }
            prev1 = m1;
            prev2 = m2;
        }
        webStatus(WebTelemetry{
            .pitch = angle,
            .err = error,
            .gy = rate,
            .req = pid,
            .pwm1 = m1.command_speed,
            .pwm2 = m2.command_speed,
            .pps1 = last_pps1,
            .pps2 = last_pps2,
            .speed = speed_pps,
            .trim = tilt_trim,
            .pos_err_cm = pos_err_pulses / pulses_per_cm,
            .t1 = static_cast<long long>(m1.total_pulses),
            .t2 = static_cast<long long>(m2.total_pulses),
            .flips = flips_ps,
            .gyrms = gyrms,
            .ready = enabled && fresh && std::fabs(error) <= 5.f && std::fabs(rate) <= 10.f,
            .armed = armed,
            .fault = fault,
        });
    }
}

static void runThresholdTest() {
    if (!motor1.init() || !motor2.init()) return;
    motor1.stop();
    motor2.stop();
    ESP_LOGI(TAG, "Uji ambang berbeban mulai dalam 5 detik; Balance nonaktif");
    vTaskDelay(pdMS_TO_TICKS(5000));
    constexpr int max_test_pct = 70; // Plafon uji singkat, bukan batas aman kontinu.
    Motor *motors[] = {&motor1, &motor2};
    for (int id = 0; id < 2; ++id) {
        auto &motor = *motors[id];
        for (int sign : {1, -1}) {
            bool found = false;
            for (int pct = 45; pct <= max_test_pct; pct += 5) {
                motor.updateEncoder();
                motor.setSpeed(sign * pct / 100.0f);
                vTaskDelay(pdMS_TO_TICKS(250));
                const auto first = motor.updateEncoder();
                vTaskDelay(pdMS_TO_TICKS(250));
                const auto second = motor.updateEncoder();
                motor.stop();
                ESP_LOGI(TAG, "AMBANG M%d sign=%+d duty=%d delta=%ld,%ld", id + 1, sign, pct,
                         static_cast<long>(first.delta_pulses), static_cast<long>(second.delta_pulses));
                const bool spinning = (first.delta_pulses >= 5 && second.delta_pulses >= 5) ||
                        (first.delta_pulses <= -5 && second.delta_pulses <= -5);
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (spinning && !found) {
                    ESP_LOGI(TAG, "HASIL M%d sign=%+d duty=%d", id + 1, sign, pct);
                    found = true;
                    break;
                }
            }
            if (!found) ESP_LOGW(TAG, "HASIL M%d sign=%+d tidak terdeteksi hingga %d", id + 1, sign, max_test_pct);
        }
    }
    ESP_LOGI(TAG, "AMBANG SELESAI: PWM mati");
}

extern "C" void app_main(void) {
    if (MODE == Mode::Threshold) {
        runThresholdTest();
        return;
    }
    if (MODE == Mode::MotorBench) {
        runMotorBenchTest();
        return;
    }
    if (!motor1.init() || !motor2.init()) {
        ESP_LOGE(TAG, "Inisialisasi motor gagal");
        return;
    }
    motor1.stop();
    motor2.stop();
    if (!mpu.init() || !mpu.calibrateGyro(300, 10)) {
        ESP_LOGE(TAG, "Inisialisasi/kalibrasi IMU gagal; PWM mati");
        return;
    }
    if (xTaskCreate(MPU_task, "mpu_task", 4096, &mpu, 5, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "Task IMU gagal dibuat; PWM mati");
        return;
    }
    if (!startRobotWeb()) {
        ESP_LOGE(TAG, "Panel gagal dimulai; cek sandi hotspot di menuconfig. Motor mati.");
        return;
    }
    BalanceLoop();
}
