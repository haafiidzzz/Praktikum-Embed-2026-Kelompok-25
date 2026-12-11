#pragma once

#include <string>
#include <cstring>
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "wifi.hpp"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"

class WifiManager {
    private:
        static constexpr const char *TAG = "softap_custom_ip";
        static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data);

    public:
        WifiManager();
        ~WifiManager();

        char *ssid = nullptr;
        char *password = nullptr;
        char *ip_address = nullptr;
        char *gateway = nullptr;
        char *subnet_mask = nullptr;

        bool init();
        void start();
};