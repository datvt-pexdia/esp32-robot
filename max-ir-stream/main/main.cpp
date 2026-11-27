// MAX IR stream: đọc cảm biến IR (bus GPIO15/16) liên tục và gửi từng mẫu lên server qua Wi-Fi (UDP).
// Không điều khiển motor (bus motor 17/18 không được khởi tạo).
//
// Wi-Fi lưu trong NVS, nhập qua cổng serial bằng tools/set_wifi.py (mật khẩu không nằm trong mã nguồn).
// Gói UDP (JSON một dòng) gửi broadcast 255.255.255.255:47800, và gửi thẳng tới IP server nếu đã đặt.
// Lệnh serial (mỗi lệnh một dòng):
//   wifi:<ssid>\x1f<password>   lưu Wi-Fi rồi khởi động lại
//   server:<ip>                 thêm đích unicast (khi router chặn broadcast); server: để xoá
//   forget                      xoá Wi-Fi đã lưu
//   d                           dò lại cảm biến IR
#include "protocol.h"

#include <array>
#include <cstdio>
#include <cstring>
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace {
constexpr gpio_num_t irTxPin = GPIO_NUM_15;
constexpr gpio_num_t irRxPin = GPIO_NUM_16;
constexpr uint16_t udpPort = 47800;

constexpr uint8_t probe = 0xfe;
constexpr uint8_t askType = 0xfc;
constexpr uint8_t operate = 0x00;
constexpr uint8_t irInit = 0xdf;
// DD = byte phát hiện (nửa cao mắt trái), D9 = analog mắt trái, DA = analog mắt phải.
// Không dùng E0..EF (module tự reset) và FD (xoá ID).
constexpr std::array<uint8_t, 3> irCmds{0xdd, 0xd9, 0xda};

rmt_channel_handle_t tx;
rmt_channel_handle_t rx;
rmt_encoder_handle_t encoder;
QueueHandle_t captures;
std::array<rmt_symbol_word_t, 48> rxSymbols;

volatile bool wifiUp = false;
volatile bool rediscoverRequest = false;
char serverIp[16] = "";
int sock = -1;

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event, void*) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(captures, &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void initBus() {
    captures = xQueueCreate(1, sizeof(size_t));
    configASSERT(captures);
    rmt_tx_channel_config_t out{};
    out.gpio_num = irTxPin;
    out.clk_src = RMT_CLK_SRC_DEFAULT;
    out.resolution_hz = 1000000;
    out.mem_block_symbols = 48;
    out.trans_queue_depth = 1;
    out.flags.io_od_mode = true;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&out, &tx));
    ESP_ERROR_CHECK(gpio_pullup_en(irTxPin));
    rmt_copy_encoder_config_t copy{};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy, &encoder));
    ESP_ERROR_CHECK(rmt_enable(tx));
    rmt_rx_channel_config_t in{};
    in.gpio_num = irRxPin;
    in.clk_src = RMT_CLK_SRC_DEFAULT;
    in.resolution_hz = 1000000;
    in.mem_block_symbols = 48;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&in, &rx));
    rmt_rx_event_callbacks_t callbacks{};
    callbacks.on_recv_done = captured;
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx, &callbacks, nullptr));
    ESP_ERROR_CHECK(rmt_enable(rx));
}

maxbus::Reply exchange(const maxbus::Commands& commands, unsigned slot) {
    const auto bytes = maxbus::frame(commands, slot);
    std::array<rmt_symbol_word_t, 33> symbols{};
    unsigned bitIndex = 0;
    for (auto byte : bytes) {
        const unsigned word = (static_cast<unsigned>(byte) << 1) | 0x600;
        for (unsigned bit = 0; bit < 11; ++bit, ++bitIndex) {
            auto& symbol = symbols[bitIndex / 2];
            if ((bitIndex & 1) == 0) {
                symbol.level0 = (word >> bit) & 1;
                symbol.duration0 = 417;
            } else {
                symbol.level1 = (word >> bit) & 1;
                symbol.duration1 = 416;
            }
        }
    }
    rmt_transmit_config_t txConfig{};
    txConfig.flags.eot_level = 1;
    using maxbus::Status;
    if (rmt_transmit(tx, encoder, symbols.data(), sizeof(symbols), &txConfig) != ESP_OK) {
        return {Status::transport_error};
    }
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(tx, -1));
    rmt_receive_config_t config{};
    config.signal_range_min_ns = 3000;
    config.signal_range_max_ns = 5000000;
    xQueueReset(captures);
    if (rmt_receive(rx, rxSymbols.data(), sizeof(rxSymbols), &config) != ESP_OK) {
        return {Status::transport_error};
    }
    size_t count = 0;
    if (xQueueReceive(captures, &count, pdMS_TO_TICKS(40)) != pdTRUE) {
        ESP_ERROR_CHECK(rmt_disable(rx));
        ESP_ERROR_CHECK(rmt_enable(rx));
        return {Status::no_reply};
    }
    std::array<maxbus::Pulse, 96> pulses{};
    size_t used = 0;
    for (size_t i = 0; i < count && i < rxSymbols.size(); ++i) {
        const auto s = rxSymbols[i];
        if (s.duration0) pulses[used++] = {s.duration0, s.level0 != 0};
        if (s.duration1) pulses[used++] = {s.duration1, s.level1 != 0};
    }
    return maxbus::decode(pulses.data(), used);
}

struct IrChain {
    maxbus::Commands cmd{probe, probe, probe, probe};
    int slot = -1;
};

IrChain discoverIr() {
    IrChain ir;
    for (unsigned round = 0; round < 12; ++round) {
        for (unsigned slot = 0; slot < 4; ++slot) {
            const uint8_t sent = ir.cmd[slot];
            const auto reply = exchange(ir.cmd, slot);
            if (reply.status != maxbus::Status::ok) continue;
            if (sent == probe && reply.value == probe) ir.cmd[slot] = askType;
            else if (sent == askType && reply.value >= 0x01 && reply.value <= 0x06) {
                ir.cmd[slot] = operate;
                if (reply.value == 0x04 && ir.slot < 0) ir.slot = static_cast<int>(slot);
            }
        }
        vTaskDelay(1);
    }
    if (ir.slot >= 0) {
        for (unsigned i = 0; i < 5; ++i) {
            maxbus::Commands f = ir.cmd;
            f[ir.slot] = irInit;
            exchange(f, ir.slot);
        }
    }
    printf("ir discovery=%s slot=%d\n", ir.slot >= 0 ? "ok" : "fail", ir.slot);
    return ir;
}

// ---------------- Wi-Fi / UDP ----------------
void onWifiEvent(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifiUp = false;
        const auto* d = static_cast<wifi_event_sta_disconnected_t*>(data);
        printf("wifi disconnected reason=%d, retry\n", d->reason);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto* e = static_cast<ip_event_got_ip_t*>(data);
        printf("wifi connected ip=" IPSTR " udp_port=%u\n", IP2STR(&e->ip_info.ip), udpPort);
        wifiUp = true;
    }
}

bool loadString(nvs_handle_t h, const char* key, char* out, size_t size) {
    size_t len = size;
    return nvs_get_str(h, key, out, &len) == ESP_OK;
}

bool startWifi() {
    char ssid[33] = "", pass[65] = "";
    nvs_handle_t h;
    if (nvs_open("net", NVS_READONLY, &h) == ESP_OK) {
        loadString(h, "ssid", ssid, sizeof(ssid));
        loadString(h, "pass", pass, sizeof(pass));
        loadString(h, "server", serverIp, sizeof(serverIp));
        nvs_close(h);
    }
    if (!ssid[0]) {
        puts("wifi not configured: run tools/set_wifi.py (IR data still printed on serial)");
        return false;
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onWifiEvent, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onWifiEvent, nullptr));
    wifi_config_t cfg{};
    strncpy(reinterpret_cast<char*>(cfg.sta.ssid), ssid, sizeof(cfg.sta.ssid));
    strncpy(reinterpret_cast<char*>(cfg.sta.password), pass, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);  // gửi đều đặn, không trễ do tiết kiệm điện
    printf("wifi connecting ssid_len=%u server=%s\n", static_cast<unsigned>(strlen(ssid)),
           serverIp[0] ? serverIp : "(broadcast)");
    return true;
}

void sendPacket(const char* text, size_t len) {
    if (!wifiUp) return;
    if (sock < 0) {
        sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) return;
        int yes = 1;
        setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    }
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(udpPort);
    to.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    sendto(sock, text, len, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    if (serverIp[0] && inet_aton(serverIp, &to.sin_addr)) {
        sendto(sock, text, len, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    }
}

void saveNet(const char* key, const char* value) {
    nvs_handle_t h;
    if (nvs_open("net", NVS_READWRITE, &h) != ESP_OK) return;
    if (value) nvs_set_str(h, key, value);
    else nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}

void handleLine(char* line) {
    if (!strncmp(line, "wifi:", 5)) {
        char* sep = strchr(line + 5, '\x1f');
        if (!sep) {
            puts("wifi: format error");
            return;
        }
        *sep = 0;
        saveNet("ssid", line + 5);
        saveNet("pass", sep + 1);
        printf("wifi saved ssid_len=%u, restarting\n", static_cast<unsigned>(strlen(line + 5)));
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (!strncmp(line, "server:", 7)) {
        saveNet("server", line[7] ? line + 7 : nullptr);
        strncpy(serverIp, line + 7, sizeof(serverIp) - 1);
        printf("server set=%s\n", serverIp[0] ? serverIp : "(broadcast)");
    } else if (!strcmp(line, "forget")) {
        saveNet("ssid", nullptr);
        saveNet("pass", nullptr);
        puts("wifi forgotten, restarting");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (!strcmp(line, "d")) {
        rediscoverRequest = true;
    }
}

void readSerial(void*) {
    char line[128];
    size_t n = 0;
    while (true) {
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (c == '\n' || c == '\r') {
            line[n] = 0;
            if (n) handleLine(line);
            n = 0;
        } else if (n + 1 < sizeof(line)) {
            line[n++] = static_cast<char>(c);
        }
    }
}

void irLoop() {
    IrChain ir = discoverIr();
    uint32_t seq = 0, errors = 0;
    int values[3] = {-1, -1, -1};
    unsigned misses = 0;
    for (unsigned i = 0;; ++i) {
        if (rediscoverRequest || ir.slot < 0 || misses >= 6) {
            rediscoverRequest = false;
            misses = 0;
            if (ir.slot < 0) vTaskDelay(pdMS_TO_TICKS(1000));
            ir = discoverIr();
            continue;
        }
        const unsigned c = i % irCmds.size();
        maxbus::Commands f = ir.cmd;
        f[ir.slot] = irCmds[c];
        const auto r = exchange(f, static_cast<unsigned>(ir.slot));
        if (r.status == maxbus::Status::ok) {
            misses = 0;
            values[c] = r.value;
        } else {
            ++misses;
            ++errors;
            values[c] = -1;
        }
        if (c == irCmds.size() - 1) {
            int8_t rssi = 0;
            wifi_ap_record_t ap;
            if (wifiUp && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
            char text[160];
            const int len = snprintf(text, sizeof(text),
                                     "{\"id\":\"max-ir\",\"seq\":%lu,\"t\":%lld,\"dd\":%d,\"d9\":%d,\"da\":%d,"
                                     "\"err\":%lu,\"rssi\":%d}",
                                     static_cast<unsigned long>(seq), esp_timer_get_time() / 1000, values[0],
                                     values[1], values[2], static_cast<unsigned long>(errors), rssi);
            sendPacket(text, static_cast<size_t>(len));
            printf("irs %s\n", text);  // server đọc được cả qua serial (--serial COMx)
            ++seq;
        }
        vTaskDelay(1);
    }
}
}  // namespace

extern "C" void app_main() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    puts("MAX IR stream | IR GPIO15/16 -> UDP 47800 | serial: wifi:, server:, forget, d");
    initBus();
    if (xTaskCreate(readSerial, "serial", 4096, nullptr, 3, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    startWifi();
    irLoop();
}
