// MAX balance: chạy thẳng trên sàn, đo tốc độ từng bánh và tự cân bằng hai bánh.
// Chỉ bus motor GPIO17/18. Không có chuyển động nào lúc khởi động.
//
// Lệnh serial (mỗi lệnh một dòng):
// Lệnh đến từ serial HOẶC từ server qua Wi-Fi (net.h, UDP 47802); log gửi lên server (UDP 47801).
//   f / b                chạy thẳng tiến / lùi trong ms (mặc định 3000, tối đa 4000)
//   s                    dừng ngay
//   d                    dò lại motor
//   ota <đường dẫn>      cập nhật firmware qua Wi-Fi từ http://<server>:8080/fw/<đường dẫn> rồi khởi động lại
//   set k=v ...          base=0x44 tl=0 tr=0 bal=0|1 ms=3000 b0=0.5 (mức bù đã học, nấc, lưu NVS)
//     base: mã tốc độ chung 0x42..0x4F; tl/tr: bù cố định từng bánh (-3..3 nấc);
//     bal=1: bù liên tục mỗi ctlUs, tối đa ±maxAdj nấc, không bao giờ dừng một bánh (như robot-max-controller).
#include "protocol.h"
#include "net.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {
constexpr gpio_num_t txPin = GPIO_NUM_17;
constexpr gpio_num_t rxPin = GPIO_NUM_18;
constexpr bool forwardCcw[] = {true, false};  // slot 0 = bánh trái, 1 = bánh phải (bench 2026-11-25)
constexpr uint8_t minSpeed = 0x42;
constexpr uint8_t maxSpeed = 0x4f;
constexpr uint8_t stopSpeed = 0x40;
constexpr uint8_t unusedSlot = 0xfe;
constexpr uint8_t idleDirection = 0x00;
constexpr int64_t maxRunUs = 4000000;      // giới hạn cứng một lượt chạy
constexpr int64_t ctlUs = 500000;          // chu kỳ bù liên tục (bản 2)
constexpr int maxJumpCodes = 10;
constexpr int64_t noMotionUs = 650000;
constexpr int zeroZoneCodes = 8;
constexpr int64_t zeroZoneFallbackUs = 1500000;
constexpr int64_t zeroZoneMaxUs = 2000000;
constexpr uint32_t settleMs = 300;

struct Config {
    int base = 0x44;
    int trim[2] = {0, 0};
    bool balance = false;
    int64_t runUs = 3000000;
};
Config cfg;

rmt_channel_handle_t tx;
rmt_channel_handle_t rx;
rmt_encoder_handle_t encoder;
QueueHandle_t captures;
QueueHandle_t cmds;
std::array<rmt_symbol_word_t, 48> rxSymbols;

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event, void*) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(captures, &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void initBus() {
    captures = xQueueCreate(1, sizeof(size_t));
    configASSERT(captures);
    rmt_tx_channel_config_t out{};
    out.gpio_num = txPin;
    out.clk_src = RMT_CLK_SRC_DEFAULT;
    out.resolution_hz = 1000000;
    out.mem_block_symbols = 48;
    out.trans_queue_depth = 1;
    out.flags.io_od_mode = true;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&out, &tx));
    ESP_ERROR_CHECK(gpio_pullup_en(txPin));
    rmt_copy_encoder_config_t copy{};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy, &encoder));
    ESP_ERROR_CHECK(rmt_enable(tx));
    rmt_rx_channel_config_t in{};
    in.gpio_num = rxPin;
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

bool validPosition(const maxbus::Reply& r) { return r.status == maxbus::Status::ok && r.value <= 0x4f; }
int magnitude(int v) { return v < 0 ? -v : v; }
int wrapDelta(int to, int from) { return ((to - from + 40) % 80 + 80) % 80 - 40; }
bool nearZero(int p) { return p <= 3 || p >= 77; }
uint8_t direction(unsigned slot, bool forward) { return forward == forwardCcw[slot] ? 0x34 : 0x24; }
int clampSpeed(int v) { return std::min<int>(maxSpeed, std::max<int>(minSpeed, v)); }

bool stopWheels(int* positions = nullptr) {
    bool valid = true;
    for (uint8_t code : {idleDirection, stopSpeed}) {
        for (unsigned slot : {0u, 1u}) {
            const auto reply = exchange({code, code, unusedSlot, unusedSlot}, slot);
            valid = valid && validPosition(reply);
            if (positions) positions[slot] = validPosition(reply) ? reply.value : -1;
        }
    }
    return valid;
}

bool discover() {
    maxbus::Commands commands{0xfe, 0xfe, 0xfe, 0xfe};
    for (unsigned slot = 0; slot < 2; ++slot) {
        bool ready = false;
        for (unsigned attempt = 0; attempt < 12 && !ready; ++attempt) {
            const auto reply = exchange(commands, slot);
            if (reply.status != maxbus::Status::ok) continue;
            if (commands[slot] == 0xfe && reply.value == 0xfe) commands[slot] = 0xfc;
            else if (commands[slot] == 0xfc && reply.value == 0x05) {
                commands[slot] = 0x00;
                ready = true;
            }
        }
        net::logf("motor slot=%u discovery=%s\n", slot, ready ? "ok" : "fail");
        if (!ready) return false;
    }
    for (unsigned round = 0; round < 2; ++round) {
        for (unsigned slot : {0u, 1u}) exchange(commands, slot);
    }
    return true;
}


// ---- bộ cân bằng bản 2 (2026-11-27) ----
// Bản 1 (mỗi 0,3 s nhảy cả nấc) làm lệch từng lượt dao động -17..+12 mã. Bản 2:
//  - "bias" (nấc, >0 = bánh trái được tăng, <0 = bánh phải được tăng), lẻ nấc nhờ xen kẽ 2 mã (sigma-delta) mỗi ditherUs;
//  - mỗi ctlUs: bias muốn = bias0 - kCum*lệch_tích_luỹ - kRate*chênh_tốc_độ, đổi tối đa maxStep/lần, ±maxDev quanh bias0;
//  - bias0 học sau mỗi lượt sạch và lưu NVS ("bal"/"b0", x100). Không dừng hay giữ bánh nào (như robot-max-controller).
constexpr int64_t ditherUs = 200000;
constexpr float kCum = 0.08f;        // nấc / mã lệch tích luỹ
constexpr float kRate = 0.08f;       // nấc / (mã/s) chênh tốc độ trong cửa sổ ctlUs
constexpr float maxStep = 0.25f;     // nấc mỗi lần chỉnh
constexpr float maxDev = 1.5f;       // nấc quanh bias0
constexpr float learnRate = 0.3f;
float bias0 = 0.5f;                  // mặc định từ bài đo 0x43 (bánh phải nhanh hơn ~13%)

void loadBias() {
    nvs_handle_t h;
    if (nvs_open("bal", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
    if (nvs_get_i32(h, "b0", &v) == ESP_OK) bias0 = v / 100.0f;
    nvs_close(h);
}

void saveBias() {
    nvs_handle_t h;
    if (nvs_open("bal", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "b0", static_cast<int32_t>(bias0 * 100.0f + (bias0 >= 0 ? 0.5f : -0.5f)));
    nvs_commit(h);
    nvs_close(h);
}

float clampf(float v, float lo, float hi) { return std::min(hi, std::max(lo, v)); }

void printConfig() {
    net::logf("config base=%02X tl=%d tr=%d bal=%d ms=%lld b0=%.2f\n", cfg.base, cfg.trim[0], cfg.trim[1], cfg.balance,
              static_cast<long long>(cfg.runUs / 1000), bias0);
}

// Một lượt chạy thẳng. Cả hai bánh bắt đầu/dừng cùng một frame; bù chỉ đổi mã tốc độ.
void run(bool forward) {
    float bias = cfg.balance ? bias0 : 0.0f;
    float acc[2] = {0.0f, 0.0f};
    int code[2] = {cfg.base, cfg.base};
    auto target = [&](unsigned s) {
        const float add = s == 0 ? std::max(0.0f, bias) : std::max(0.0f, -bias);
        return cfg.base + cfg.trim[s] + add;
    };
    auto dither = [&]() {  // sigma-delta: trung bình theo thời gian = target
        for (unsigned s : {0u, 1u}) {
            const float t = target(s);
            const int lo = static_cast<int>(t);
            acc[s] += t - lo;
            int c = lo;
            if (acc[s] >= 1.0f) {
                acc[s] -= 1.0f;
                c = lo + 1;
            }
            code[s] = clampSpeed(c);
        }
    };
    auto speedFrame = [&]() {
        return maxbus::Commands{static_cast<uint8_t>(code[0]), static_cast<uint8_t>(code[1]), unusedSlot, unusedSlot};
    };
    dither();
    const maxbus::Commands dirs{direction(0, forward), direction(1, forward), unusedSlot, unusedSlot};
    net::logf("run begin dir=%s base=%02X code=%02X,%02X bal=%d bias=%.2f ms=%lld\n", forward ? "forward" : "reverse",
              cfg.base, code[0], code[1], cfg.balance, bias, static_cast<long long>(cfg.runUs / 1000));
    exchange(speedFrame(), 0);
    exchange(speedFrame(), 1);

    int position[] = {-1, -1}, lastKnown[] = {-1, -1}, travel[] = {0, 0}, lastTravel[] = {0, 0};
    bool untrusted[] = {false, false};
    unsigned errors[] = {0, 0};
    int64_t firstValid[] = {-1, -1};
    const int64_t start = esp_timer_get_time();
    int64_t lastMotion[] = {start, start};
    int64_t nextCtl = start + ctlUs, nextDither = start + ditherUs;
    int64_t moveStart[] = {-1, -1};
    float biasSum = 0.0f;
    int biasN = 0;
    const char* reason = "time_limit";
    const int64_t limit = std::min(cfg.runUs, maxRunUs);

    for (unsigned i = 0; esp_timer_get_time() - start < limit; ++i) {
        char c = 0;
        if (xQueueReceive(cmds, &c, 0) == pdTRUE) {
            reason = "console_stop";
            break;
        }
        bool sendSpeed = false;
        if (esp_timer_get_time() >= nextDither) {
            nextDither += ditherUs;
            const int old0 = code[0], old1 = code[1];
            dither();
            sendSpeed = code[0] != old0 || code[1] != old1;
        }
        const unsigned slot = i % 2;
        // frame tốc độ cũng được motor trả vị trí (như STOP 0x40), nên vẫn dùng làm một lần đọc
        const auto reply = exchange(sendSpeed ? speedFrame() : dirs, slot);
        const int64_t now = esp_timer_get_time();
        const bool valid = validPosition(reply);
        if (valid) {
            errors[slot] = 0;
            const int prev = position[slot] >= 0 ? position[slot] : lastKnown[slot];
            const int delta = prev >= 0 ? wrapDelta(reply.value, prev) : 0;
            const bool zeroGlitch = reply.value == 0 && prev >= 0 && !nearZero(prev);
            if (zeroGlitch || magnitude(delta) > maxJumpCodes) {
                if (!untrusted[slot]) net::logf("position_glitch slot=%u prev=%02X rx=%02X\n", slot, prev, reply.value);
                untrusted[slot] = true;
            } else {
                if (position[slot] >= 0) travel[slot] += delta;
                else firstValid[slot] = now;
                if (position[slot] >= 0 && position[slot] != reply.value) {
                    lastMotion[slot] = now;
                    if (moveStart[slot] < 0) moveStart[slot] = now;
                }
                position[slot] = reply.value;
            }
        } else if (++errors[slot] >= 2) {
            reason = "feedback_lost";
            break;
        }
        net::logf("sample t_ms=%lld slot=%u rx=%02X travel=%d,%d code=%02X,%02X%s\n",
                  static_cast<long long>((now - start) / 1000), slot, reply.value, travel[0], travel[1], code[0], code[1],
                  sendSpeed ? " speed" : "");
        int64_t stallUs = noMotionUs;
        if (valid && reply.value == 0) {
            const int64_t movingUs = lastMotion[slot] - firstValid[slot];
            const int dist = magnitude(travel[slot]);
            int64_t zoneUs = zeroZoneFallbackUs;
            if (firstValid[slot] >= 0 && movingUs >= 300000 && dist >= 4) {
                zoneUs = static_cast<int64_t>(zeroZoneCodes) * 3 * movingUs / (2 * dist);
            }
            stallUs = std::min(std::max(noMotionUs, zoneUs), zeroZoneMaxUs);
        }
        if (!untrusted[slot] && valid && now - lastMotion[slot] > stallUs) {
            net::logf("stall slot=%u still_ms=%lld\n", slot, static_cast<long long>((now - lastMotion[slot]) / 1000));
            reason = "stall";
            break;
        }
        if (cfg.balance && now >= nextCtl) {
            nextCtl += ctlUs;
            const int t0 = magnitude(travel[0]), t1 = magnitude(travel[1]);
            if (!untrusted[0] && !untrusted[1]) {
                const int e = t0 - t1;  // >0: trái đi trước
                const float rateDiff = ((t0 - lastTravel[0]) - (t1 - lastTravel[1])) / (ctlUs / 1e6f);
                const float want = clampf(bias0 - kCum * e - kRate * rateDiff, bias0 - maxDev, bias0 + maxDev);
                bias += clampf(want - bias, -maxStep, maxStep);
                net::logf("bal t_ms=%lld err=%d rate_diff=%.1f bias=%.2f target=%.2f,%.2f\n",
                          static_cast<long long>((now - start) / 1000), e, rateDiff, bias, target(0), target(1));
            }
            lastTravel[0] = t0;
            lastTravel[1] = t1;
            biasSum += bias;
            ++biasN;
        }
        vTaskDelay(1);
    }
    const int64_t ranUs = esp_timer_get_time() - start;
    int atStop[] = {-1, -1}, atSettle[] = {-1, -1};
    const bool a = stopWheels(atStop);
    vTaskDelay(pdMS_TO_TICKS(settleMs));
    const bool b = stopWheels(atSettle);
    int drift[] = {0, 0};
    for (unsigned s : {0u, 1u}) {
        if (!untrusted[s] && atSettle[s] >= 0 && position[s] >= 0) {
            const int d = wrapDelta(atSettle[s], position[s]);
            if (magnitude(d) <= maxJumpCodes) drift[s] = d;
        }
    }
    double rate[2];
    for (unsigned s : {0u, 1u}) {
        const int64_t from = moveStart[s] >= 0 ? moveStart[s] : start;
        const double secs = std::max<double>(0.1, (start + ranUs - from) / 1e6);
        rate[s] = magnitude(travel[s]) / secs;
    }
    const bool stopOk = a && b && atStop[0] == atSettle[0] && atStop[1] == atSettle[1];
    const int eFinal = magnitude(travel[0]) - magnitude(travel[1]);
    const float avgBias = biasN ? biasSum / biasN : bias;
    net::logf("run end dir=%s reason=%s base=%02X trim=%d,%d bal=%d final_code=%02X,%02X ran_ms=%lld "
              "travel=%d,%d drift=%d,%d rate=%.1f,%.1f start_ms=%lld,%lld untrusted=%d,%d avg_bias=%.2f stop=%s\n",
              forward ? "forward" : "reverse", reason, cfg.base, cfg.trim[0], cfg.trim[1], cfg.balance, code[0], code[1],
              static_cast<long long>(ranUs / 1000), magnitude(travel[0]), magnitude(travel[1]), drift[0], drift[1],
              rate[0], rate[1], static_cast<long long>(moveStart[0] >= 0 ? (moveStart[0] - start) / 1000 : -1),
              static_cast<long long>(moveStart[1] >= 0 ? (moveStart[1] - start) / 1000 : -1), untrusted[0], untrusted[1],
              avgBias, stopOk ? "ok" : "unconfirmed");
    // học bias0: lượt sạch, có cân bằng, đếm được cả hai bánh
    if (cfg.balance && !strcmp(reason, "time_limit") && stopOk && !untrusted[0] && !untrusted[1]) {
        const float old = bias0;
        bias0 = clampf(bias0 + learnRate * (avgBias - bias0) - 0.02f * eFinal, -2.0f, 2.0f);
        saveBias();
        net::logf("learn b0=%.2f (was %.2f, avg_bias=%.2f, err=%d)\n", bias0, old, avgBias, eFinal);
    }
}

void applySet(char* line) {
    char* save = nullptr;
    for (char* tok = strtok_r(line, " ", &save); tok; tok = strtok_r(nullptr, " ", &save)) {
        char* eq = strchr(tok, '=');
        if (!eq) continue;
        *eq = 0;
        const long v = strtol(eq + 1, nullptr, 0);
        if (!strcmp(tok, "base")) cfg.base = clampSpeed(static_cast<int>(v));
        else if (!strcmp(tok, "tl")) cfg.trim[0] = std::max(-3L, std::min(3L, v));
        else if (!strcmp(tok, "tr")) cfg.trim[1] = std::max(-3L, std::min(3L, v));
        else if (!strcmp(tok, "bal")) cfg.balance = v != 0;
        else if (!strcmp(tok, "ms")) cfg.runUs = std::max(300L, std::min(4000L, v)) * 1000LL;
        else if (!strcmp(tok, "b0")) {
            bias0 = clampf(strtof(eq + 1, nullptr), -2.0f, 2.0f);
            saveBias();
        }
    }
    printConfig();
}

char otaPath[128];

// Một dòng lệnh, từ serial hoặc từ server (UDP).
void handleLine(char* line) {
    if (net::handleWifiLine(line)) return;
    if (strlen(line) == 1 && strchr("fbsd", line[0])) {
        xQueueOverwrite(cmds, &line[0]);
    } else if (!strncmp(line, "set ", 4)) {
        applySet(line + 4);
    } else if (!strncmp(line, "ota ", 4)) {  // chuyển cho vòng chính: chỉ một tác vụ dùng bus motor
        snprintf(otaPath, sizeof(otaPath), "%s", line + 4);
        const char o = 'o';
        xQueueOverwrite(cmds, &o);
    } else if (!strcmp(line, "cfg")) {
        printConfig();
    } else {
        net::logf("unknown command: %s\n", line);
    }
}

void readSerial(void*) {
    char line[96];
    size_t n = 0;
    while (true) {
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(1);  // >= 1 tick: pdMS_TO_TICKS(5) = 0 ở 100 Hz làm tác vụ này chiếm CPU
            continue;
        }
        if (c != '\n' && c != '\r') {
            if (n + 1 < sizeof(line)) line[n++] = static_cast<char>(c);
            continue;
        }
        line[n] = 0;
        if (n) handleLine(line);
        n = 0;
    }
}
}  // namespace

extern "C" void app_main() {
    cmds = xQueueCreate(1, sizeof(char));
    configASSERT(cmds);
    initBus();
    net::onLine = handleLine;
    net::start();
    loadBias();
    if (xTaskCreate(readSerial, "serial", 4096, nullptr, 3, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    net::logf("MAX balance | f/b=run s=stop d=rediscover | set base=0x44 tl=0 tr=0 bal=0 ms=3000\n");
    bool ready = discover();
    for (unsigned retry = 0; !ready && retry < 10; ++retry) {  // motor có thể có điện sau ESP32 (bật pin)
        vTaskDelay(pdMS_TO_TICKS(1000));
        net::logf("discovery retry %u\n", retry + 1);
        ready = discover();
    }
    ready = stopWheels() && ready;
    net::logf("ready=%d\n", ready);
    printConfig();
    unsigned idle = 0;
    for (;;) {
        char c = 0;
        if (net::otaBusy) {  // đang ghi firmware: không phát frame motor
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (xQueueReceive(cmds, &c, 0) != pdTRUE) {
            net::heartbeat(ready);
            if (ready) {
                exchange({idleDirection, idleDirection, unusedSlot, unusedSlot}, idle);  // giữ lệnh dừng như MeccaBrain
                idle ^= 1u;
            }
            vTaskDelay(ready ? 1 : pdMS_TO_TICKS(200));
            continue;
        }
        if (c == 'o') {
            stopWheels();
            net::startOta(otaPath);
        } else if (c == 's') {
            stopWheels();
            net::logf("stopped\n");
        } else if (c == 'd') {
            ready = discover();
            ready = stopWheels() && ready;
            net::logf("ready=%d\n", ready);
        } else if (!ready) {
            net::logf("not ready: send d\n");
        } else {
            run(c == 'f');
        }
    }
}
