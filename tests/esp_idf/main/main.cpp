#include <sendspin/server/server.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <optional>
#include <vector>
#include "driver/uart.h"
#include "driver/i2s_std.h"
#include "esp_attr.h"
#include <exception>
#include <memory>
#include <utility>
#include <cstdlib>
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs_flash.h"

using namespace sendspin::server;
static constexpr const char* LEFT_URL = "ws://192.168.0.49:8928/sendspin";
static constexpr const char* RIGHT_URL = "ws://192.168.0.44:8928/sendspin";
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

// The WROOM is the I2S clock master. The CAM only receives clocks and PCM.
static constexpr uint32_t SAMPLE_RATE = 48000;
static constexpr size_t FRAMES_PER_READ = 480;  // 10 ms
static constexpr size_t CHANNELS = 2;

// Count completed DMA buffers and queue overruns in the ISR; do not log there.
static portMUX_TYPE dma_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t dma_bytes_total = 0;
static uint32_t dma_bytes_overrun = 0;

static bool IRAM_ATTR on_dma_receive(i2s_chan_handle_t, i2s_event_data_t* event, void*) {
    portENTER_CRITICAL_ISR(&dma_mux);
    dma_bytes_total += static_cast<uint32_t>(event->size);
    portEXIT_CRITICAL_ISR(&dma_mux);
    return false;
}
static bool IRAM_ATTR on_dma_overrun(i2s_chan_handle_t, i2s_event_data_t* event, void*) {
    portENTER_CRITICAL_ISR(&dma_mux);
    dma_bytes_overrun += static_cast<uint32_t>(event->size);
    portEXIT_CRITICAL_ISR(&dma_mux);
    return false;
}

struct DmaCounters {
    uint32_t total;
    uint32_t overrun;
};
static DmaCounters dma_snapshot() {
    portENTER_CRITICAL(&dma_mux);
    DmaCounters result{dma_bytes_total, dma_bytes_overrun};
    portEXIT_CRITICAL(&dma_mux);
    return result;
}

class I2sCapture {
public:
    i2s_chan_handle_t rx = nullptr;
    bool enabled = false;

    esp_err_t start() {
        i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_SLAVE);
        chan.dma_desc_num = 4;
        chan.dma_frame_num = 240; // 5 ms per DMA buffer, 20 ms total capacity
        esp_err_t err = i2s_new_channel(&chan, nullptr, &rx);
        if (err != ESP_OK) return err;
        i2s_std_config_t std_cfg{};
        std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
        std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
        std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_16BIT;
        std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
        std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
        std_cfg.gpio_cfg.bclk = GPIO_NUM_14;
        std_cfg.gpio_cfg.ws = GPIO_NUM_15;
        std_cfg.gpio_cfg.din = GPIO_NUM_13;
        std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
        err = i2s_channel_init_std_mode(rx, &std_cfg);
        if (err != ESP_OK) return err;
        i2s_event_callbacks_t cbs{};
        cbs.on_recv = on_dma_receive;
        cbs.on_recv_q_ovf = on_dma_overrun;
        err = i2s_channel_register_event_callback(rx, &cbs, nullptr);
        if (err != ESP_OK) return err;
        err = i2s_channel_enable(rx);
        enabled = (err == ESP_OK);
        return err;
    }
    ~I2sCapture() {
        if (enabled) i2s_channel_disable(rx);
        if (rx) i2s_del_channel(rx);
    }
    I2sCapture() = default;
    I2sCapture(const I2sCapture&) = delete;
    I2sCapture& operator=(const I2sCapture&) = delete;
};

static void print_groups(SendspinServer& server) {
    for (const auto& g : server.groups()) {
        printf("GROUP: %s members=%u state=%d id=%llu\n",
               g.name.c_str(), unsigned(g.client_ids.size()), int(g.playback_state),
               static_cast<unsigned long long>(g.id.value));
    }
}

// Keep task priority unchanged for baseline; optionally raise it while receiving.
// The I2S read blocks between buffers, so other tasks still get CPU time.
class PriorityGuard {
    UBaseType_t old_;
public:
    explicit PriorityGuard(bool high) : old_(uxTaskPriorityGet(nullptr)) {
        if (high) vTaskPrioritySet(nullptr, 12);
    }
    ~PriorityGuard() { vTaskPrioritySet(nullptr, old_); }
    PriorityGuard(const PriorityGuard&) = delete;
    PriorityGuard& operator=(const PriorityGuard&) = delete;
};

static void stream_audio(SendspinServer& server, bool forward, bool high) {
    std::shared_ptr<GroupInput> input;
    if (forward) {
        auto group = server.default_group();
        if (!group) { puts("No default group."); return; }
        bool has_member = false;
        for (const auto& g : server.groups())
            if (g.id == *group && !g.client_ids.empty()) has_member = true;
        if (!has_member) { puts("No approved speaker in default group. Connect and approve first."); return; }

        InputOptions options;
        options.format = {SAMPLE_RATE, static_cast<uint8_t>(CHANNELS), SampleFormat::S16};
        options.kind = InputKind::LIVE;
        options.write_jitter_us = 20000;
        auto opened = server.open_input(*group, options);
        printf("OPEN INPUT: %d\n", int(opened.result));
        if (opened.result != OpenInputResult::OK || !opened.input) return;
        input = std::move(opened.input);
        for (int i = 0; i < 200 && input->state() == InputState::FULL; ++i)
            vTaskDelay(pdMS_TO_TICKS(10));
        if (input->state() != InputState::OPEN) {
            printf("Input not ready: %d\n", int(input->state()));
            input->stop();
            return;
        }
    }

    I2sCapture capture;
    auto err = capture.start();
    if (err != ESP_OK) {
        printf("I2S initialization failed: %s\n", esp_err_to_name(err));
        if (input) input->stop();
        return;
    }
    PriorityGuard priority(high);
    printf("%s ON: 48000 Hz / 16-bit / stereo, priority=%u. Press q to stop.\n",
           forward ? "AUDIO" : "CAPTURE ONLY", unsigned(uxTaskPriorityGet(nullptr)));
    print_heap();

    static int16_t pcm[FRAMES_PER_READ * CHANNELS];
    int64_t last_report = server.now_us();
    int64_t last_capture = last_report;
    auto previous_dma = dma_snapshot();
    bool active = false;
    uint32_t frames_in = 0, frames_written = 0, frames_dropped = 0, timeouts = 0;
    uint32_t reads = 0, writes = 0;
    int64_t read_us = 0, write_us = 0, max_write_us = 0;
    int peak[2] = {0, 0};

    while (true) {
        uint8_t c = 0;
        bool quit = false;
        while (uart_read_bytes(UART_NUM_0, &c, 1, 0) == 1) {
            if (c == 'q' || c == 'Q') { quit = true; break; }
        }
        if (quit) break;
        if (input && !(xEventGroupGetBits(wifi_events) & BIT0)) {
            puts("WiFi lost; stopping audio.");
            break;
        }
        if (input) {
            auto state = input->state();
            if (state == InputState::STOP_LATCHED || state == InputState::CLOSED) {
                printf("Server ended input: %d\n", int(state));
                break;
            }
        }

        size_t bytes = 0;
        int64_t read_start = server.now_us();
        err = i2s_channel_read(capture.rx, pcm, sizeof(pcm), &bytes, 50);
        int64_t now = server.now_us();
        read_us += now - read_start;
        ++reads;
        if (err == ESP_ERR_TIMEOUT) ++timeouts;
        else if (err != ESP_OK) {
            printf("I2S read error: %s\n", esp_err_to_name(err));
            break;
        }
        const size_t frames = bytes / (sizeof(int16_t) * CHANNELS);
        if (frames && bytes % (sizeof(int16_t) * CHANNELS) == 0) {
            last_capture = now;
            active = true;
            frames_in += frames;
            for (size_t i = 0; i < frames * CHANNELS; ++i) {
                int v = pcm[i];
                if (v < 0) v = -v;
                if (v > peak[i % CHANNELS]) peak[i % CHANNELS] = v;
            }
            if (input) {
                int64_t write_start = server.now_us();
                const auto result = input->write(pcm, frames);
                int64_t duration = server.now_us() - write_start;
                write_us += duration;
                if (duration > max_write_us) max_write_us = duration;
                ++writes;
                frames_written += result.frames;
                frames_dropped += frames - result.frames;
                if (result.state == InputState::STOP_LATCHED || result.state == InputState::CLOSED)
                    break;
            }
        } else if (active && now - last_capture > 500000) {
            if (input) input->stop();
            active = false;
            puts("I2S data absent: waiting for new samples.");
        }
        now = server.now_us();
        if (now - last_report >= 2000000) {
            auto current_dma = dma_snapshot();
            // The unsigned difference also handles wraparound.
            uint32_t dma_frames = (current_dma.total - previous_dma.total) / 4;
            uint32_t overrun_frames = (current_dma.overrun - previous_dma.overrun) / 4;
            const auto dt = now - last_report;
            const unsigned rate = static_cast<unsigned>(uint64_t(frames_in) * 1000000ULL / dt);
            const unsigned dma_rate = static_cast<unsigned>(uint64_t(dma_frames) * 1000000ULL / dt);
            printf("%s frames/s=%u dma_frames/s=%u dma_overrun_frames=%u "
                   "in=%u written=%u dropped=%u peakL=%d peakR=%d timeouts=%u\n",
                   forward ? "AUDIO" : "CAPTURE", rate, dma_rate, unsigned(overrun_frames),
                   unsigned(frames_in), unsigned(frames_written), unsigned(frames_dropped),
                   peak[0], peak[1], unsigned(timeouts));
            printf("TIMING read_avg_us=%lld write_avg_us=%lld write_max_us=%lld server_latency_ms=%lld\n",
                   static_cast<long long>(reads ? read_us / reads : 0),
                   static_cast<long long>(writes ? write_us / writes : 0),
                   static_cast<long long>(max_write_us),
                   input ? static_cast<long long>(input->latency_us() / 1000) : -1LL);
            print_heap();
            previous_dma = current_dma;
            last_report = now;
            frames_in = frames_written = frames_dropped = timeouts = reads = writes = 0;
            read_us = write_us = max_write_us = 0;
            peak[0] = peak[1] = 0;
        }
    }
    if (input) input->stop();
    puts("AUDIO/CAPTURE OFF. I2S released; back to command prompt.");
}

static void request_format(SendspinServer& server, bool pcm) {
    std::optional<StreamFormat> format;
    if (pcm) format = StreamFormat{StreamCodec::PCM, SAMPLE_RATE, 2, 16};
    for (const auto& c : server.clients()) {
        if (!c.connected || c.accepted || (c.url != LEFT_URL && c.url != RIGHT_URL)) continue;
        printf("FORMAT PREFERENCE %s %s accepted=%d\n", c.name.c_str(),
               pcm ? "PCM 48000/2/16" : "automatic",
               server.set_player_format(c.client_id, format));
    }
    puts("Preference only: speaker can fall back if requested format is unsupported.");
}

extern "C" void app_main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    ESP_ERROR_CHECK(nvs_flash_init()); // Never erase existing NVS automatically.
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
    puts("\nTV Sendspin stage 3: I2S diagnostics. WiFi details are not echoed or saved.");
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
    const char* target = LEFT_URL;
    puts("Commands: connect left | connect right | select left | select right");
    puts("clients | groups | approve | pair | code <digits> | volume 0-100 | heap | stop");
    puts("capture | capture high | audio | audio high | pcm | auto");
    while (true) {
        auto cmd = read_line();
        if (cmd == "connect" || cmd == "connect left" || cmd == "connect right") {
            if (cmd == "connect left") target = LEFT_URL;
            if (cmd == "connect right") target = RIGHT_URL;
            printf("Dial %s accepted: %d\n", target, server.connect_url(target));
        } else if (cmd == "select left" || cmd == "select right") {
            target = cmd == "select left" ? LEFT_URL : RIGHT_URL;
            printf("Selected: %s\n", target);
        } else if (cmd == "groups") {
            print_groups(server);
        } else if (cmd == "pcm" || cmd == "auto") {
            request_format(server, cmd == "pcm");
        } else if (cmd == "audio" || cmd == "audio high" || cmd == "capture" || cmd == "capture high") {
            try {
                stream_audio(server, cmd.rfind("audio", 0) == 0,
                             cmd == "audio high" || cmd == "capture high");
            } catch (const std::exception& e) {
                printf("Audio error: %s\n", e.what());
            }
        } else if (cmd.rfind("volume ", 0) == 0) {
            char* end = nullptr;
            const char* start = cmd.c_str() + 7;
            long value = std::strtol(start, &end, 10);
            auto group = server.default_group();
            if (end == start || *end != '\0' || value < 0 || value > 100 || !group)
                puts("Use volume 0-100.");
            else
                printf("Volume request accepted: %d\n",
                       server.set_group_volume(*group, static_cast<uint32_t>(value)));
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
                if (c.connected && !c.accepted && c.url == target) { selected = c; break; }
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
