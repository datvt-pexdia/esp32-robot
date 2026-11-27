// Mạng cho robot MAX: Wi-Fi (thông tin trong NVS "net", nhập bằng max-ir-stream/tools/set_wifi.py),
// gửi log lên server và nhận lệnh từ server qua UDP.
//   log  : robot -> server, cổng 47801, mỗi gói "LOG <dòng>" (gửi thẳng tới server đã biết, chưa biết thì broadcast)
//   lệnh : server -> robot, cổng 47802, mỗi gói là một hoặc nhiều dòng lệnh; robot nhớ IP người gửi làm server
// Dùng: net::onLine = handler; net::start(); rồi net::logf(...) thay printf.
#pragma once

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_ota_ops.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace net {
constexpr uint16_t logPort = 47801;
constexpr uint16_t cmdPort = 47802;
constexpr uint16_t irPort = 47800;   // mẫu IR JSON (cùng định dạng max-ir-stream, cho trang radar)

inline volatile bool up = false;
inline int sock = -1;
inline volatile uint32_t serverAddr = 0;  // IP server (network order), học từ gói lệnh hoặc NVS "server"
inline void (*onLine)(char* line) = nullptr;

inline void saveString(const char* key, const char* value) {
    nvs_handle_t h;
    if (nvs_open("net", NVS_READWRITE, &h) != ESP_OK) return;
    if (value) nvs_set_str(h, key, value);
    else nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}

inline void send(const char* text, size_t len, uint16_t port = logPort) {
    if (!up || sock < 0) return;
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(port);
    to.sin_addr.s_addr = serverAddr ? serverAddr : htonl(INADDR_BROADCAST);
    sendto(sock, text, len, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
}

// printf ra serial và gửi cùng dòng lên server.
inline void logf(const char* fmt, ...) {
    char buf[300] = "LOG ";
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + 4, sizeof(buf) - 5, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    size_t len = 4 + std::min<size_t>(n, sizeof(buf) - 6);
    fputs(buf + 4, stdout);
    if (len > 4 && buf[len - 1] == '\n') --len;  // gói UDP không cần xuống dòng
    send(buf, len);
}

inline void rxTask(void*) {
    char buf[256];
    while (true) {
        sockaddr_in from{};
        socklen_t fl = sizeof(from);
        const int n = recvfrom(sock, buf, sizeof(buf) - 1, 0, reinterpret_cast<sockaddr*>(&from), &fl);
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        buf[n] = 0;
        serverAddr = from.sin_addr.s_addr;
        char* save = nullptr;  // strtok_r: handler (applySet) cũng tách chuỗi
        for (char* line = strtok_r(buf, "\r\n", &save); line; line = strtok_r(nullptr, "\r\n", &save)) {
            if (onLine && *line) onLine(line);
        }
    }
}

inline void onEvent(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        up = false;
        printf("wifi disconnected reason=%d, retry\n", static_cast<wifi_event_sta_disconnected_t*>(data)->reason);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto* e = static_cast<ip_event_got_ip_t*>(data);
        up = true;
        logf("wifi connected ip=" IPSTR " log_port=%u cmd_port=%u reset_reason=%d up_s=%lld\n", IP2STR(&e->ip_info.ip),
             logPort, cmdPort, static_cast<int>(esp_reset_reason()), esp_timer_get_time() / 1000000);
    }
}

// Khởi động NVS + Wi-Fi + socket lệnh. Trả false nếu chưa có Wi-Fi (vẫn chạy được qua serial).
inline bool start() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    char ssid[33] = "", pass[65] = "", server[16] = "";
    nvs_handle_t h;
    if (nvs_open("net", NVS_READONLY, &h) == ESP_OK) {
        size_t l = sizeof(ssid);
        nvs_get_str(h, "ssid", ssid, &l);
        l = sizeof(pass);
        nvs_get_str(h, "pass", pass, &l);
        l = sizeof(server);
        nvs_get_str(h, "server", server, &l);
        nvs_close(h);
    }
    if (server[0]) {
        in_addr a;
        if (inet_aton(server, &a)) serverAddr = a.s_addr;
    }
    if (!ssid[0]) {
        puts("wifi not configured: run max-ir-stream/tools/set_wifi.py (serial still works)");
        return false;
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onEvent, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onEvent, nullptr));
    wifi_config_t cfg{};
    strncpy(reinterpret_cast<char*>(cfg.sta.ssid), ssid, sizeof(cfg.sta.ssid));
    strncpy(reinterpret_cast<char*>(cfg.sta.password), pass, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    // 14 dBm (đơn vị 0,25 dBm): robot ở gần máy tính; giảm xung dòng lúc phát, 2026-11-27 OTA bị sụt áp (reset=9)
    esp_wifi_set_max_tx_power(56);

    sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    sockaddr_in me{};
    me.sin_family = AF_INET;
    me.sin_port = htons(cmdPort);
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock, reinterpret_cast<sockaddr*>(&me), sizeof(me));
    xTaskCreate(rxTask, "net_rx", 4096, nullptr, 4, nullptr);
    printf("wifi connecting ssid_len=%u\n", static_cast<unsigned>(strlen(ssid)));
    return true;
}

// Lệnh serial "wifi:<ssid>\x1f<pass>" (tương thích set_wifi.py): lưu rồi khởi động lại.
inline bool handleWifiLine(char* line) {
    if (strncmp(line, "wifi:", 5) != 0) return false;
    char* sep = strchr(line + 5, '\x1f');
    if (!sep) return true;
    *sep = 0;
    saveString("ssid", line + 5);
    saveString("pass", sep + 1);
    printf("wifi saved ssid_len=%u, restarting\n", static_cast<unsigned>(strlen(line + 5)));
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
    return true;
}
// ---- cập nhật firmware qua Wi-Fi ----
inline char otaUrl[160];
inline volatile bool otaBusy = false;  // vòng chính ngừng nói chuyện với motor khi đang ghi flash (2026-11-27: watchdog ngắt)

inline void otaTask(void*) {
    logf("ota begin url=%s running=%s\n", otaUrl, esp_ota_get_running_partition()->label);
    esp_http_client_config_t http{};
    http.url = otaUrl;
    http.timeout_ms = 15000;
    http.keep_alive_enable = true;
    esp_https_ota_config_t cfg{};
    cfg.http_config = &http;
    const esp_err_t err = esp_https_ota(&cfg);
    if (err == ESP_OK) {
        logf("ota ok, restarting\n");
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
    logf("ota failed err=%s\n", esp_err_to_name(err));
    otaBusy = false;
    vTaskDelete(nullptr);
}

// path: đường dẫn trên server (vd. max-balance/max_balance.bin) hoặc URL đầy đủ http://...
inline void startOta(const char* path) {
    if (!strncmp(path, "http://", 7)) {
        snprintf(otaUrl, sizeof(otaUrl), "%s", path);
    } else {
        if (!serverAddr) {
            logf("ota failed: server unknown\n");
            return;
        }
        in_addr a;
        a.s_addr = serverAddr;
        snprintf(otaUrl, sizeof(otaUrl), "http://%s:8080/fw/%s", inet_ntoa(a), path);
    }
    otaBusy = true;
    xTaskCreate(otaTask, "ota", 8192, nullptr, 5, nullptr);
}
// Nhịp tim mỗi 2 s (không in serial): "HB ready=1 up_s=123 rssi=-60 reset=1". Server dùng để biết robot còn
// sống; reset = esp_reset_reason() (1 bật nguồn, 9 sụt áp/brownout, 3 phần mềm, 4 panic...).
inline void heartbeat(bool ready, const char* extra = "") {
    static int64_t next = 0;
    const int64_t now = esp_timer_get_time();
    if (now < next) return;
    next = now + 2000000;
    int rssi = 0;
    wifi_ap_record_t ap;
    if (up && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
    char b[160];
    const int n = snprintf(b, sizeof(b), "HB ready=%d up_s=%lld rssi=%d reset=%d %s", ready, now / 1000000, rssi,
                           static_cast<int>(esp_reset_reason()), extra);
    send(b, static_cast<size_t>(n));
}
}  // namespace net
