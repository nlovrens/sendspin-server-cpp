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
        esp_wifi_connect();
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_events, BIT0);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        // Keep the system event task's work minimal; log IP in app_main.
        xEventGroupSetBits(wifi_events, BIT0);
    }
}

class Store final : public PersistenceProvider {
    nvs_handle_t handle_;
public:
    explicit Store(nvs_handle_t handle) : handle_(handle) {}
    std::optional<std::vector<uint8_t>> load_blob(const std::string& key) override {
        size_t n = 0;
        auto err = nvs_get_blob(handle_, key.c_str(), nullptr, &n);
        if (err == ESP_ERR_NVS_NOT_FOUND) return std::nullopt;
        if (err != ESP_OK || n > 4096) {
            printf("NVS read error: %s\n", esp_err_to_name(err));
            return std::vector<uint8_t>{};
        }
        std::vector<uint8_t> data(n);
        if (nvs_get_blob(handle_, key.c_str(), data.data(), &n) != ESP_OK)
            return std::vector<uint8_t>{};
        return data;
    }
    bool save_blob(const std::string& key, const uint8_t* data, size_t len) override {
        return nvs_set_blob(handle_, key.c_str(), data, len) == ESP_OK &&
               nvs_commit(handle_) == ESP_OK;
    }
};

class Listener final : public ServerListener {
public:
    void on_client_connected(const ClientInfo& c) override {
        printf("CONNECTED: %s %s paired=%d unpaired_access=%d\n",
               c.name.c_str(), c.address.c_str(), c.paired, c.unpaired_access);
    }
    void on_client_disconnected(const ClientInfo& c, const ClientDisconnect& d) override {
        printf("DISCONNECTED: %s reason=%d\n", c.name.c_str(), int(d.reason));
    }
    void on_approval_needed(const ClientInfo& c) override {
        printf("APPROVAL NEEDED: %s; enter approve\n", c.name.c_str());
    }
    void on_pairing_required(const ClientInfo& c) override {
        printf("PAIRING REQUIRED: %s; dynamic digits=%d static=%d token=%d\n",
               c.name.c_str(), c.pairing_offers.dynamic_digits,
               c.pairing_offers.static_pairing_code, c.pairing_offers.pairing_psk);
    }
    void on_pairing_pending(const ClientInfo& c, std::string_view message) override {
        printf("PAIRING PENDING: %s: %.*s\n", c.name.c_str(),
               int(message.size()), message.data());
    }
    void on_pairing_code_needed(const ClientInfo&, PairMethod, CodeFormat) override {
        puts("PAIRING CODE NEEDED: enter code <digits>");
    }
    void on_pairing_result(const ClientInfo&, PairingResult r) override {
        printf("PAIRING RESULT: %d (0 = paired)\n", int(r));
    }
    void on_error(const ServerError& e) override {
        printf("SERVER ERROR: kind=%d url=%s\n", int(e.kind), e.url.c_str());
    }
};

static void print_heap() {
    printf("Internal free=%u largest=%u PSRAM free=%u\n",
           unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
           unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
           unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

extern "C" void app_main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    ESP_ERROR_CHECK(nvs_flash_init()); // Never erase existing NVS automatically.
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
    puts("\nTV Sendspin connection test. WiFi details are not echoed or saved.");
    std::string ssid, pass;
    do { puts("Enter WiFi SSID:"); ssid = read_line(); } while (ssid.size() > 32);
    do { puts("Enter WPA WiFi password:"); pass = read_line(); }
    while (pass.size() < 8 || pass.size() > 64);

    wifi_events = xEventGroupCreate();
    configASSERT(wifi_events != nullptr);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t* sta_netif = esp_netif_create_default_wifi_sta();
    configASSERT(sta_netif != nullptr);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, nullptr));
    wifi_config_t cfg{};
    memcpy(cfg.sta.ssid, ssid.data(), ssid.size());
    memcpy(cfg.sta.password, pass.data(), pass.size());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    memset(cfg.sta.password, 0, sizeof(cfg.sta.password));
    pass.assign(pass.size(), '\0');
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    xEventGroupWaitBits(wifi_events, BIT0, pdFALSE, pdTRUE, portMAX_DELAY);

    puts("STEP 1: WiFi initialization complete");
    esp_netif_ip_info_t ip_info{};
    ESP_ERROR_CHECK(esp_netif_get_ip_info(sta_netif, &ip_info));
    printf("WiFi connected: " IPSTR "\n", IP2STR(&ip_info.ip));
    print_heap();
    printf("Stack remaining: %u bytes\n",
           unsigned(uxTaskGetStackHighWaterMark(nullptr)));

    puts("STEP 2: Opening NVS");
    nvs_handle_t nvs;
    ESP_ERROR_CHECK(nvs_open("tv_sendspin", NVS_READWRITE, &nvs));

    puts("STEP 3: Creating persistence provider");
    Store store(nvs);

    puts("STEP 4: Creating listener");
    Listener listener;

    puts("STEP 5: Creating Sendspin server");
    SendspinServer server;

    puts("STEP 6: Creating server configuration");
    ServerConfig config;
    config.name = "TV Sendspin Test";
    config.browse = false;
    config.advertise = false;
    config.approve_all_clients = false;
    config.log_level = LogLevel::INFO;
    config.log = [](LogLevel level, std::string_view line) {
        printf("SENDSPIN %d: %.*s\n", int(level), int(line.size()), line.data());
    };
    print_heap();
    puts("STEP 7: Starting Sendspin server");
    auto result = server.start(config, &store, &listener);
    printf("START RESULT: %d\n", int(result));
    if (result != StartResult::OK) return;
    printf("Server listening on %u\n", unsigned(server.listen_port()));
    print_heap();
    puts("Commands: connect | clients | approve | pair | code <digits> | heap | stop");
    while (true) {
        auto cmd = read_line();
        if (cmd == "connect") {
            printf("Dial accepted: %d\n", server.connect_url(URL));
        } else if (cmd == "clients") {
            for (const auto& c : server.clients())
                printf("%s %s %s connected=%d paired=%d\n", c.name.c_str(),
                       c.address.c_str(), c.url.c_str(), c.connected, c.paired);
        } else if (cmd == "heap") {
            print_heap();
        } else if (cmd == "stop") {
            server.stop();
            puts("Server stopped. Reset ESP32 to restart.");
            break;
        } else {
            auto clients = server.clients();
            std::optional<ClientInfo> selected;
            for (const auto& c : clients)
                if (c.connected && !c.accepted && c.url == URL) { selected = c; break; }
            if (!selected) { puts("No connected target speaker."); continue; }
            bool ok = false;
            if (cmd == "approve")
                ok = server.approve(selected->client_id, ApprovalScope::PLAYBACK);
            else if (cmd == "pair") {
                PairingOptions options;
                if (selected->pairing_offers.dynamic_digits)
                    options.method = PairMethod::DYNAMIC_PAIRING_CODE;
                else if (selected->pairing_offers.static_pairing_code)
                    options.method = PairMethod::STATIC_PAIRING_CODE;
                else { puts("No compatible digit pairing method offered."); continue; }
                ok = server.begin_pairing(selected->client_id, options);
            } else if (cmd.rfind("code ", 0) == 0)
                ok = server.submit_pairing_code(selected->client_id, cmd.substr(5));
            else { puts("Unknown command."); continue; }
            printf("Request accepted: %d\n", ok);
        }
    }
}
