#include "include/robot_web.hpp"
#include <cstdio>
#include <cstring>
#include <cmath>
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"

namespace {
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
WebControl c;
WebTelemetry tel;
bool clear_fault_req = false;
bool set_home_req = false;
extern const char page[] asm("_binary_robot_html_start");

float finiteOrZero(float v) { return std::isfinite(v) ? v : 0.0f; }

esp_err_t home(httpd_req_t *r) {
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    return httpd_resp_sendstr(r, page);
}

esp_err_t state(httpd_req_t *r) {
    portENTER_CRITICAL(&lock);
    auto copy = c;
    auto t = tel;
    portEXIT_CRITICAL(&lock);
    const unsigned up_s = static_cast<unsigned>(esp_timer_get_time() / 1000000ULL);
    const int rst = static_cast<int>(esp_reset_reason());
    char json[1024];
    snprintf(json, sizeof json,
             "{\"pitch\":%.2f,\"err\":%.2f,\"gy\":%.1f,\"req\":%.3f,"
             "\"pwm1\":%.3f,\"pwm2\":%.3f,\"pps1\":%.1f,\"pps2\":%.1f,"
             "\"speed\":%.1f,\"trim\":%.3f,\"pos_err\":%.1f,\"t1\":%lld,\"t2\":%lld,"
             "\"armed\":%d,\"ready\":%d,\"fault\":%d,\"en\":%d,\"up\":%u,\"rst\":%d,"
             "\"kp\":%.5f,\"ki\":%.5f,\"kd\":%.5f,\"upright\":%.3f,"
             "\"trim_gain\":%.5f,\"min_pwm\":%.3f,\"pos_kp\":%.3f,\"pos_ki\":%.3f,"
             "\"drive_speed\":%.0f,\"turn_speed\":%.0f,"
             "\"flips\":%.1f,\"gyrms\":%.1f,\"knee\":%.3f,\"alpha\":%.2f,"
             "\"accel\":%.2f,\"bemf\":%.5f,\"drv_trim\":%.4f,\"mk\":%.3f,\"kv\":%.5f}",
             t.pitch, t.err, t.gy, t.req,
             t.pwm1, t.pwm2, t.pps1, t.pps2,
             t.speed, t.trim, t.pos_err_cm, t.t1, t.t2,
             t.armed, t.ready, t.fault, copy.balance_enabled ? 1 : 0, up_s, rst,
             copy.kp, copy.ki, copy.kd, copy.upright,
             copy.trim_gain, copy.min_pwm, copy.pos_kp, copy.pos_ki,
             copy.drive_speed, copy.turn_speed,
             t.flips, t.gyrms, copy.knee, copy.alpha_pwm,
             copy.accel, copy.bemf, copy.drv_trim, copy.mk, copy.kv);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, json);
}

esp_err_t command(httpd_req_t *r) {
    char key[8];
    if (httpd_req_get_hdr_value_str(r, "X-Robot", key, sizeof key) != ESP_OK || strcmp(key, "1"))
        return httpd_resp_send_err(r, HTTPD_403_FORBIDDEN, "Forbidden");
    char s[160]{};
    if (!r->content_len || r->content_len >= sizeof s)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Bad request");
    for (size_t offset = 0; offset < r->content_len;) {
        int n = httpd_req_recv(r, s + offset, r->content_len - offset);
        if (n <= 0) return ESP_FAIL;
        offset += n;
    }
    if (strlen(s) != r->content_len)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Bad request");

    float p = 0, i = 0, d = 0, up = 0, tg = 0, mp = 0, pkp = 0, pki = 0, dspd = 0, tspd = 0;
    float a_knee = 0, a_alpha = 0, a_acc = 0, a_bemf = 0, a_dt = 0, a_mk = 0, a_kv = 0;
    int mv_d = 0, mv_t = 0;
    int end = 0;
    const bool mv_cmd = sscanf(s, "move %d %d%n", &mv_d, &mv_t, &end) == 2 &&
                        static_cast<size_t>(end) == r->content_len &&
                        mv_d >= -1 && mv_d <= 1 && mv_t >= -1 && mv_t <= 1;
    const bool spd_cmd = sscanf(s, "speed %f %f%n", &dspd, &tspd, &end) == 2 &&
                         static_cast<size_t>(end) == r->content_len &&
                         dspd >= 150.0f && dspd <= 900.0f && tspd >= 120.0f && tspd <= 600.0f;
    const bool adv7 = sscanf(s, "adv %f %f %f %f %f %f %f%n", &a_knee, &a_alpha, &a_acc, &a_bemf, &a_dt, &a_mk, &a_kv, &end) == 7 &&
                      static_cast<size_t>(end) == r->content_len &&
                      a_mk >= 0.0f && a_mk <= 0.60f && a_kv >= 0.0f && a_kv <= 0.0010f;
    if (!adv7) { a_mk = -1.0f; }
    const bool adv_cmd = (adv7 || (sscanf(s, "adv %f %f %f %f %f%n", &a_knee, &a_alpha, &a_acc, &a_bemf, &a_dt, &end) == 5 &&
                         static_cast<size_t>(end) == r->content_len)) &&
                         a_knee >= 0.02f && a_knee <= 0.30f && a_alpha >= 0.10f && a_alpha <= 1.0f &&
                         a_acc >= 0.3f && a_acc <= 4.0f && a_bemf >= 0.0f && a_bemf <= 0.0006f &&
                         a_dt >= 0.0015f && a_dt <= 0.0060f;
    const bool gains = sscanf(s, "pid %f %f %f%n", &p, &i, &d, &end) == 3 &&
                       static_cast<size_t>(end) == r->content_len &&
                       p >= 0 && p <= .35f && i >= 0 && i <= .10f && d >= 0 && d <= .020f;
    const bool tune5 = sscanf(s, "tune %f %f %f %f %f%n", &p, &i, &d, &up, &tg, &end) == 5 &&
                       static_cast<size_t>(end) == r->content_len &&
                       p >= 0 && p <= .35f && i >= 0 && i <= .10f && d >= 0 && d <= .020f &&
                       up >= -10.0f && up <= 10.0f && tg >= 0.0f && tg <= 0.010f;
    const bool tune8 = sscanf(s, "tune %f %f %f %f %f %f %f %f%n",
                              &p, &i, &d, &up, &tg, &mp, &pkp, &pki, &end) == 8 &&
                       static_cast<size_t>(end) == r->content_len &&
                       p >= 0 && p <= .35f && i >= 0 && i <= .10f && d >= 0 && d <= .020f &&
                       up >= -10.0f && up <= 10.0f && tg >= 0.0f && tg <= 0.010f &&
                       mp >= 0.0f && mp <= 0.65f && pkp >= 0.0f && pkp <= 3.0f &&
                       pki >= 0.0f && pki <= 1.0f;

    const char *moves[] = {"hold", "forward", "back", "left", "right"};
    int m = -1;
    for (int j = 0; j < 5; ++j) if (!strcmp(moves[j], s)) m = j;

    bool ok = true;
    uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    if (!strcmp(s, "stop")) {
        c.balance_enabled = false;
        c.move_lease = 0;
        c.drive = c.turn = 0;
    } else if (!strcmp(s, "clear") && !tel.armed && !c.balance_enabled) {
        clear_fault_req = true;
        c.balance_enabled = false;
        c.move_lease = 0;
        c.drive = c.turn = 0;
    } else if (!strcmp(s, "sethome")) {
        set_home_req = true;
    } else if (adv_cmd) {
        c.knee = a_knee;
        c.alpha_pwm = a_alpha;
        c.accel = a_acc;
        c.bemf = a_bemf;
        c.drv_trim = a_dt;
        if (a_mk >= 0.0f) { c.mk = a_mk; c.kv = a_kv; }
    } else if (spd_cmd) {
        c.drive_speed = dspd;
        c.turn_speed = tspd;
    } else if (!strcmp(s, "arm") && tel.ready && !tel.fault && !tel.armed && !c.balance_enabled) {
        c.balance_enabled = true;
        c.move_lease = now + 600000;
        c.drive = c.turn = 0;
    } else if (mv_cmd && c.balance_enabled && !tel.fault) {
        c.move_lease = now + 600000;
        c.drive = mv_d;
        c.turn = mv_t;
    } else if (m >= 0 && c.balance_enabled && !tel.fault) {
        c.move_lease = now + 600000;
        c.drive = (m == 1) - (m == 2);
        c.turn = (m == 4) - (m == 3);
    } else if (gains && !tel.armed && !c.balance_enabled) {
        c.kp = p;
        c.ki = i;
        c.kd = d;
    } else if (tune8 && !tel.fault) {
        // Boleh live saat balancing (ubah sedikit-sedikit saja!)
        c.kp = p;
        c.ki = i;
        c.kd = d;
        c.upright = up;
        c.trim_gain = tg;
        c.min_pwm = mp;
        c.pos_kp = pkp;
        c.pos_ki = pki;
    } else if (tune5 && !tel.armed && !c.balance_enabled) {
        c.kp = p;
        c.ki = i;
        c.kd = d;
        c.upright = up;
        c.trim_gain = tg;
    } else {
        ok = false;
    }
    portEXIT_CRITICAL(&lock);
    return ok ? httpd_resp_sendstr(r, "OK")
              : httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Ditolak: cek kesiapan, status motor dan batas gain");
}
} // namespace

WebControl webControl() {
    portENTER_CRITICAL(&lock);
    auto copy = c;
    portEXIT_CRITICAL(&lock);
    return copy;
}

bool webConsumeClearFault() {
    portENTER_CRITICAL(&lock);
    bool res = clear_fault_req;
    clear_fault_req = false;
    portEXIT_CRITICAL(&lock);
    return res;
}

bool webConsumeSetHome() {
    portENTER_CRITICAL(&lock);
    bool res = set_home_req;
    set_home_req = false;
    portEXIT_CRITICAL(&lock);
    return res;
}

void webStatus(const WebTelemetry &t) {
    portENTER_CRITICAL(&lock);
    tel = t;
    tel.pitch = finiteOrZero(t.pitch);
    tel.err = finiteOrZero(t.err);
    tel.gy = finiteOrZero(t.gy);
    tel.req = finiteOrZero(t.req);
    tel.pwm1 = finiteOrZero(t.pwm1);
    tel.pwm2 = finiteOrZero(t.pwm2);
    tel.pps1 = finiteOrZero(t.pps1);
    tel.pps2 = finiteOrZero(t.pps2);
    tel.speed = finiteOrZero(t.speed);
    tel.trim = finiteOrZero(t.trim);
    tel.pos_err_cm = finiteOrZero(t.pos_err_cm);
    tel.flips = finiteOrZero(t.flips);
    tel.gyrms = finiteOrZero(t.gyrms);
    if (tel.fault) {
        c.balance_enabled = false;
        c.move_lease = 0;
        c.drive = c.turn = 0;
    }
    portEXIT_CRITICAL(&lock);
}

bool startRobotWeb() {
    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK ||
        !esp_netif_create_default_wifi_ap())
        return false;
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    init.nvs_enable = 0;
    if (esp_wifi_init(&init) != ESP_OK) return false;
    wifi_config_t ap{};
    strcpy(reinterpret_cast<char *>(ap.ap.ssid), "BOT");
    constexpr char password[] = CONFIG_ROBOT_AP_PASSWORD;
    if (sizeof password < 9 || sizeof password > 64) return false;
    memcpy(ap.ap.password, password, sizeof password);
    ap.ap.channel = 6;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_AP, &ap) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
        return false;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.recv_wait_timeout = 1;
    cfg.lru_purge_enable = true;
    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &cfg) != ESP_OK) return false;
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = home, .user_ctx = nullptr},
        {.uri = "/status", .method = HTTP_GET, .handler = state, .user_ctx = nullptr},
        {.uri = "/command", .method = HTTP_POST, .handler = command, .user_ctx = nullptr},
    };
    for (const auto &r : routes)
        if (httpd_register_uri_handler(server, &r) != ESP_OK) {
            httpd_stop(server);
            return false;
        }
    puts("Hotspot Balance-Robot | http://192.168.4.1");
    return true;
}
