#include "./include/wifi.hpp"

WifiManager::WifiManager() = default;
WifiManager::~WifiManager() = default;

void WifiManager::wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_START) {
        ESP_LOGI(TAG, "SoftAP aktif");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STOP) {
        ESP_LOGI(TAG, "SoftAP dimatikan");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "Client terhubung, MAC=" MACSTR ", AID=%d",
                MAC2STR(event->mac), event->aid);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "Client terputus, MAC=" MACSTR ", AID=%d",
                MAC2STR(event->mac), event->aid);
    }
}

bool WifiManager::init() {
    if (ip_address == nullptr || gateway == nullptr || subnet_mask == nullptr) {
        ESP_LOGE(TAG, "IP address, gateway, atau subnet mask belum diisi");
        return false;
    }

    esp_netif_t *netif = esp_netif_create_default_wifi_ap();
    if (netif == nullptr) {
        ESP_LOGE(TAG, "Gagal membuat default SoftAP netif");
        return false;
    }

    esp_netif_ip_info_t ip_info{};
    ip_info.ip.addr = esp_ip4addr_aton(ip_address);
    ip_info.gw.addr = esp_ip4addr_aton(gateway);
    ip_info.netmask.addr = esp_ip4addr_aton(subnet_mask);

    esp_err_t err = esp_netif_dhcps_stop(netif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
        ESP_LOGE(TAG, "Gagal menghentikan DHCPS: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_netif_set_ip_info(netif, &ip_info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal mengatur IP info: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_netif_dhcps_start(netif);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal menjalankan DHCPS: %s", esp_err_to_name(err));
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal esp_wifi_init: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiManager::wifi_event_handler, this, nullptr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gagal mendaftarkan event handler: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

void WifiManager::start() {
    if (ssid == nullptr) {
        ESP_LOGE(TAG, "SSID belum diisi");
        return;
    }

    const char *pass = (password != nullptr) ? password : "";

    wifi_config_t wifi_config = {};

    std::strncpy(reinterpret_cast<char *>(wifi_config.ap.ssid),
                 ssid, sizeof(wifi_config.ap.ssid) - 1);
    wifi_config.ap.ssid_len = static_cast<uint8_t>(std::strlen(ssid));
    wifi_config.ap.channel = 1;
    wifi_config.ap.max_connection = 4;
    wifi_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;

    if (std::strlen(pass) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    } else {
        std::strncpy(reinterpret_cast<char *>(wifi_config.ap.password),
                     pass, sizeof(wifi_config.ap.password) - 1);
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "SoftAP dimulai dengan SSID: %s, Password: %s", ssid, password);
}