#include <sendspin/server/server.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <optional>
#include <vector>
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs_flash.h"

using namespace sendspin::server;
static constexpr const char* URL = "ws://192.168.0.49:8928/sendspin";
static EventGroupHandle_t wifi_events;

static std::string read_line() {
    std::string s;
    bool overflow = false;
    for (;;) {
        uint8_t c;
        if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (c == '\r' || c == '\n') {
            if (overflow) { s.clear(); overflow = false; puts("Too long; retry."); }
            else if (!s.empty()) return s;
        } else if (c == 8 || c == 127) {
            if (!s.empty()) s.pop_back();
        } else if (c >= 32 && c != 127) {
            if (s.size() < 128) s += static_cast<char>(c);
            else overflow = true;
        }
    }
}

static void wifi_event(void*, esp_event_base_t base, int32_t id, void*) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
0 MB
