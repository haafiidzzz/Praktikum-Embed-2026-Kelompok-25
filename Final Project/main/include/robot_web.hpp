#pragma once
#include <cstdint>

struct WebControl {
    float kp = 0.17f, ki = 0.0f, kd = 0.0055f;
    float upright = 1.00f;
    float trim_gain = 0.0070f;
    float min_pwm = 0.53f;
    float pos_kp = 0.55f;
    float pos_ki = 0.06f;
    float drive_speed = 500.0f; // Kecepatan maju/mundur halus & responsif (pps)
    float turn_speed = 340.0f;  // Kecepatan putar halus (pps, setara kecepatan linear)
    // Parameter lanjutan (live via perintah "adv")
    float knee = 0.12f;         // Lebar zona linear smoothPwm (diam tenang gyrms ~0.9-1.7!)
    float alpha_pwm = 0.65f;    // Low-pass PWM stabil tanpa phase-lag
    float accel = 1.4f;         // Ramp maju/mundur lembut
    float bemf = 0.00020f;      // Feedforward back-EMF satu arah yang aman (tanpa runaway)
    float drv_trim = 0.0034f;   // Batas trim saat jalan (x drive_speed derajat)
    float mk = 0.0f;            // 0 = mode aman tanpa runaway/jatuh
    float kv = 0.00020f;        // Back-EMF dua arah (hanya jika mk > 0)
    int drive = 0, turn = 0;
    bool balance_enabled = false; // Tetap seimbang walau Wi-Fi terputus (hanya mati jika Stop / Fault)
    uint64_t move_lease = 0;      // Timeout khusus perintah gerak (kembali hold jika sinyal putus)
};

struct WebTelemetry {
    float pitch = 0.0f;
    float err = 0.0f;
    float gy = 0.0f;
    float req = 0.0f;
    float pwm1 = 0.0f;
    float pwm2 = 0.0f;
    float pps1 = 0.0f;
    float pps2 = 0.0f;
    float speed = 0.0f;
    float trim = 0.0f;
    float pos_err_cm = 0.0f;
    long long t1 = 0;
    long long t2 = 0;
    float flips = 0.0f;   // Pergantian tanda PWM per detik (indikator jitter)
    float gyrms = 0.0f;   // RMS gyro 1 detik terakhir (dps)
    bool ready = false;
    bool armed = false;
    bool fault = false;
};

WebControl webControl();
bool webConsumeClearFault();
bool webConsumeSetHome();
void webStatus(const WebTelemetry &t);
bool startRobotWeb();
