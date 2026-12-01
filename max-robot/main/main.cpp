// MAX robot: motor (GPIO17/18) + cảm biến IR (GPIO15/16) + Wi-Fi (net.h).
// - Hai bus chạy song song, mỗi bus một tác vụ: tác vụ IR đọc DD/D9/DA liên tục, gửi mẫu lên radar (UDP 47800);
//   vòng chính giữ bus motor (frame dừng lúc rảnh, chạy, đi dạo) và đọc ảnh chụp IR mới nhất.
// - Lệnh từ server (UDP 47802) hoặc serial, mỗi dòng một lệnh:
//     q / e       quay tại chỗ trái / phải 90° (tbase, cân bằng quãng hai bánh)
//     f / b       chạy thẳng tiến / lùi cfg.runUs (tối đa 4 s), có cân bằng bản 2 (max-balance)
//     w           đi dạo wsec giây (tối đa 300): đi thẳng, gặp vật (~16 cm) thì quay tại chỗ từng 30° tới khi IR hết thấy, không lùi
//     s           dừng ngay (cả khi đang đi dạo)
//     c           lấy lại mức nền IR (đứng yên, không có vật phía trước)
//     d           dò lại motor + IR
//     cfg         in cấu hình
//     set k=v ... base=0x43 tl=0 tr=0 bal=1 ms=1500 b0=0.5 wsec=60 thr=50
//     ota <đường dẫn>  cập nhật firmware từ http://<server>:8080/fw/<đường dẫn>
// - Không có chuyển động nào lúc khởi động.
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
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {
// ---------------- bus ----------------
struct Bus {
    gpio_num_t txPin;
    gpio_num_t rxPin;
    rmt_channel_handle_t tx = nullptr;
    rmt_channel_handle_t rx = nullptr;
    rmt_encoder_handle_t encoder = nullptr;
    QueueHandle_t done = nullptr;
    std::array<rmt_symbol_word_t, 48> symbols{};
};
Bus motorBus{GPIO_NUM_17, GPIO_NUM_18};
Bus irBus{GPIO_NUM_15, GPIO_NUM_16};

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event, void* ctx) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(static_cast<QueueHandle_t>(ctx), &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void initBus(Bus& bus) {
    bus.done = xQueueCreate(1, sizeof(size_t));
    configASSERT(bus.done);
    rmt_tx_channel_config_t out{};
    out.gpio_num = bus.txPin;
    out.clk_src = RMT_CLK_SRC_DEFAULT;
    out.resolution_hz = 1000000;
    out.mem_block_symbols = 48;
    out.trans_queue_depth = 1;
    out.flags.io_od_mode = true;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&out, &bus.tx));
    ESP_ERROR_CHECK(gpio_pullup_en(bus.txPin));
    rmt_copy_encoder_config_t copy{};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy, &bus.encoder));
    ESP_ERROR_CHECK(rmt_enable(bus.tx));
    rmt_rx_channel_config_t in{};
    in.gpio_num = bus.rxPin;
    in.clk_src = RMT_CLK_SRC_DEFAULT;
    in.resolution_hz = 1000000;
    in.mem_block_symbols = 48;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&in, &bus.rx));
    rmt_rx_event_callbacks_t callbacks{};
    callbacks.on_recv_done = captured;
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(bus.rx, &callbacks, bus.done));
    ESP_ERROR_CHECK(rmt_enable(bus.rx));
}

// Mỗi bus chỉ được dùng từ MỘT tác vụ (motor: vòng chính, IR: irTask).
maxbus::Reply exchange(Bus& bus, const maxbus::Commands& commands, unsigned slot) {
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
    if (rmt_transmit(bus.tx, bus.encoder, symbols.data(), sizeof(symbols), &txConfig) != ESP_OK) {
        return {Status::transport_error};
    }
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(bus.tx, -1));
    rmt_receive_config_t config{};
    config.signal_range_min_ns = 3000;
    config.signal_range_max_ns = 5000000;
    xQueueReset(bus.done);
    if (rmt_receive(bus.rx, bus.symbols.data(), sizeof(bus.symbols), &config) != ESP_OK) {
        return {Status::transport_error};
    }
    size_t count = 0;
    if (xQueueReceive(bus.done, &count, pdMS_TO_TICKS(40)) != pdTRUE) {
        ESP_ERROR_CHECK(rmt_disable(bus.rx));
        ESP_ERROR_CHECK(rmt_enable(bus.rx));
        return {Status::no_reply};
    }
    std::array<maxbus::Pulse, 96> pulses{};
    size_t used = 0;
    for (size_t i = 0; i < count && i < bus.symbols.size(); ++i) {
        const auto s = bus.symbols[i];
        if (s.duration0) pulses[used++] = {s.duration0, s.level0 != 0};
        if (s.duration1) pulses[used++] = {s.duration1, s.level1 != 0};
    }
    return maxbus::decode(pulses.data(), used);
}

// ---------------- IR (tác vụ riêng) ----------------
constexpr uint8_t probe = 0xfe, askType = 0xfc, operate = 0x00, irInit = 0xdf;
constexpr std::array<uint8_t, 3> irCmds{0xdd, 0xd9, 0xda};  // không dùng E0..EF (module tự reset), FD (xoá ID)

struct IrSnap {
    uint32_t seq = 0;   // tăng mỗi bộ 3 lần đọc
    int dd = -1, d9 = -1, da = -1;
    int s9 = -1, sa = -1;  // trung vị 5 mẫu gần nhất
    int64_t t = 0;
};
IrSnap irSnap;
portMUX_TYPE irLock = portMUX_INITIALIZER_UNLOCKED;
volatile bool irOk = false;
volatile bool irRediscover = false;

IrSnap readIr() {
    taskENTER_CRITICAL(&irLock);
    const IrSnap s = irSnap;
    taskEXIT_CRITICAL(&irLock);
    return s;
}

int median5(const std::array<int, 5>& a, int n) {
    std::array<int, 5> b{};
    for (int i = 0; i < n; ++i) b[i] = a[i];
    std::sort(b.begin(), b.begin() + n);
    return b[n / 2];
}

// trung vị của tối đa 3 mẫu mới nhất trong vòng 5 (k = vị trí ghi kế tiếp)
int medianLast3(const std::array<int, 5>& a, int k, int n) {
    const int m = std::min(3, n);
    std::array<int, 3> b{};
    for (int i = 0; i < m; ++i) b[i] = a[(k - 1 - i + 10) % 5];
    std::sort(b.begin(), b.begin() + m);
    return b[m / 2];
}

void irTask(void*) {
    maxbus::Commands chain{probe, probe, probe, probe};
    int slot = -1;
    std::array<int, 5> h9{}, ha{};
    int n9 = 0, na = 0, k9 = 0, ka = 0;
    int vals[3] = {-1, -1, -1};
    unsigned misses = 0;
    uint32_t seq = 0, errors = 0;
    for (unsigned i = 0;; ++i) {
        if (net::otaBusy) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (slot < 0 || misses >= 6 || irRediscover) {
            irOk = false;
            irRediscover = false;
            misses = 0;
            chain = {probe, probe, probe, probe};
            slot = -1;
            for (unsigned round = 0; round < 12; ++round) {
                for (unsigned sl = 0; sl < 4; ++sl) {
                    const uint8_t sent = chain[sl];
                    const auto r = exchange(irBus, chain, sl);
                    if (r.status != maxbus::Status::ok) continue;
                    if (sent == probe && r.value == probe) chain[sl] = askType;
                    else if (sent == askType && r.value >= 0x01 && r.value <= 0x06) {
                        chain[sl] = operate;
                        if (r.value == 0x04 && slot < 0) slot = static_cast<int>(sl);
                    }
                }
                vTaskDelay(1);
            }
            if (slot >= 0) {
                for (unsigned k = 0; k < 5; ++k) {
                    maxbus::Commands f = chain;
                    f[slot] = irInit;
                    exchange(irBus, f, slot);
                }
            }
            irOk = slot >= 0;
            net::logf("ir discovery=%s slot=%d\n", irOk ? "ok" : "fail", slot);
            if (!irOk) vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        const unsigned c = i % irCmds.size();
        maxbus::Commands f = chain;
        f[slot] = irCmds[c];
        const auto r = exchange(irBus, f, static_cast<unsigned>(slot));
        if (r.status == maxbus::Status::ok) {
            misses = 0;
            vals[c] = r.value;
            if (c == 1) { h9[k9] = r.value; k9 = (k9 + 1) % 5; n9 = std::min(5, n9 + 1); }
            if (c == 2) { ha[ka] = r.value; ka = (ka + 1) % 5; na = std::min(5, na + 1); }
        } else {
            ++misses;
            ++errors;
            vals[c] = -1;
        }
        if (c == irCmds.size() - 1) {
            IrSnap s;
            s.seq = ++seq;
            s.dd = vals[0];
            s.d9 = vals[1];
            s.da = vals[2];
            s.s9 = n9 ? medianLast3(h9, k9, n9) : -1;
            s.sa = na ? medianLast3(ha, ka, na) : -1;
            s.t = esp_timer_get_time();
            taskENTER_CRITICAL(&irLock);
            irSnap = s;
            taskEXIT_CRITICAL(&irLock);
            char text[160];
            const int len = snprintf(text, sizeof(text),
                                     "{\"id\":\"max-ir\",\"seq\":%lu,\"t\":%lld,\"dd\":%d,\"d9\":%d,\"da\":%d,\"err\":%lu}",
                                     static_cast<unsigned long>(seq), s.t / 1000, s.dd, s.d9, s.da,
                                     static_cast<unsigned long>(errors));
            net::send(text, static_cast<size_t>(len), net::irPort);
        }
        vTaskDelay(1);
    }
}

// ---------------- motor ----------------
constexpr bool forwardCcw[] = {true, false};  // slot 0 = bánh trái, 1 = bánh phải (bench 2026-11-25)
constexpr int minSpeed = 0x42, maxSpeed = 0x4f;
constexpr uint8_t stopSpeed = 0x40, unusedSlot = 0xfe, idleDirection = 0x00;
constexpr int64_t maxRunUs = 4000000;
constexpr int maxJumpCodes = 10;
constexpr int64_t noMotionUs = 650000;
constexpr int zeroZoneCodes = 8;
constexpr int64_t zeroZoneFallbackUs = 1500000;
constexpr int64_t zeroZoneMaxUs = 2000000;
constexpr uint32_t settleMs = 300;
constexpr int wheelDiameterMm = 80, trackWidthMm = 153, codesPerRev = 80;
constexpr int turnCodes(int deg) {
    return (deg * trackWidthMm * codesPerRev + 180 * wheelDiameterMm) / (360 * wheelDiameterMm);
}

struct Config {
    int base = 0x43;      // 0x43: bài đo 27/11 chạy sạch trên pin; 0x42 bánh phải có lúc không chạy
    int trim[2] = {0, 0};
    bool balance = true;
    int64_t runUs = 1500000;
    int wanderS = 60;
    int irRise = 50;      // chênh so với nền để coi là vật cản. Tường 27/11: 26 cm +33, 16 cm +60 (~2,7/cm) -> dừng ~16 cm
    int turnBase = 0x45;  // quay tại chỗ cần lực hơn (lốp miết ngang): ở 0x43 bánh trái đứng yên (27/11)
};
Config cfg;
QueueHandle_t cmds;
volatile bool motorReady = false;
const char* volatile mode = "idle";

bool validPosition(const maxbus::Reply& r) { return r.status == maxbus::Status::ok && r.value <= 0x4f; }
int magnitude(int v) { return v < 0 ? -v : v; }
int wrapDelta(int to, int from) { return ((to - from + 40) % 80 + 80) % 80 - 40; }
bool nearZero(int p) { return p <= 3 || p >= 77; }
uint8_t direction(unsigned slot, bool forward) { return forward == forwardCcw[slot] ? 0x34 : 0x24; }
int clampSpeed(int v) { return std::min(maxSpeed, std::max(minSpeed, v)); }
float clampf(float v, float lo, float hi) { return std::min(hi, std::max(lo, v)); }

bool stopWheels(int* positions = nullptr) {
    bool valid = true;
    for (uint8_t code : {idleDirection, stopSpeed}) {
        for (unsigned slot : {0u, 1u}) {
            const auto reply = exchange(motorBus, {code, code, unusedSlot, unusedSlot}, slot);
            valid = valid && validPosition(reply);
            if (positions) positions[slot] = validPosition(reply) ? reply.value : -1;
        }
    }
    return valid;
}

bool discoverMotors() {
    maxbus::Commands commands{0xfe, 0xfe, 0xfe, 0xfe};
    for (unsigned slot = 0; slot < 2; ++slot) {
        bool ready = false;
        for (unsigned attempt = 0; attempt < 12 && !ready; ++attempt) {
            const auto reply = exchange(motorBus, commands, slot);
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
        for (unsigned slot : {0u, 1u}) exchange(motorBus, commands, slot);
    }
    return stopWheels();
}

// ---- cân bằng bản 2 (max-balance, đo 27/11: lệch ±2 mã/lượt) ----
constexpr int64_t ctlUs = 500000, ditherUs = 200000;
constexpr float kCum = 0.08f, kRate = 0.08f, maxStep = 0.25f, maxDev = 1.5f, learnRate = 0.3f;
float bias0 = 0.5f;   // đi thẳng (học, NVS "b0")
// Quay tại chỗ: hai chiều lệch khác nhau (27/11 đi dạo: quay trái 17/17 28/26 ở bs≈-0.2, quay phải 38/46 51/66;
// quay phải đều lại khi bù ≈ +0.9) -> học riêng từng chiều
float biasSpinL = -0.2f;  // NVS "bsl"
float biasSpinR = 0.9f;   // NVS "bsr"

void loadBias() {
    nvs_handle_t h;
    if (nvs_open("bal", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
    if (nvs_get_i32(h, "b0", &v) == ESP_OK) bias0 = v / 100.0f;
    if (nvs_get_i32(h, "bsl", &v) == ESP_OK) biasSpinL = v / 100.0f;
    if (nvs_get_i32(h, "bsr", &v) == ESP_OK) biasSpinR = v / 100.0f;
    nvs_close(h);
}

void saveBias() {
    nvs_handle_t h;
    if (nvs_open("bal", NVS_READWRITE, &h) != ESP_OK) return;
    auto r = [](float b) { return static_cast<int32_t>(b * 100.0f + (b >= 0 ? 0.5f : -0.5f)); };
    nvs_set_i32(h, "b0", r(bias0));
    nvs_set_i32(h, "bsl", r(biasSpinL));
    nvs_set_i32(h, "bsr", r(biasSpinR));
    nvs_commit(h);
    nvs_close(h);
}

// ---- phát hiện vật cản từ IR ----
struct Detector {
    float base[2] = {-1, -1};
    int over[2] = {0, 0};
    int ddSeen = 0;
    uint32_t lastSeq = 0;
    int64_t lastCreep = 0;
};
Detector det;

struct Obstacle {
    bool hit = false;
    bool eye[2] = {false, false};
    int rise[2] = {0, 0};
    int dd = -1;
};

// Mỗi bộ mẫu IR mới: nền giảm nhanh theo số (tắt đèn), tăng chậm (~0,5/s) khi không có vật.
Obstacle detectorUpdate() {
    Obstacle o;
    const IrSnap s = readIr();
    if (s.seq == det.lastSeq || s.s9 < 0 || s.sa < 0 || det.base[0] < 0) return o;
    det.lastSeq = s.seq;
    const int v[2] = {s.s9, s.sa};
    const int64_t now = esp_timer_get_time();
    const bool creep = now - det.lastCreep > 1000000;
    if (creep) det.lastCreep = now;
    for (int e = 0; e < 2; ++e) {
        if (v[e] < det.base[e]) det.base[e] += (v[e] - det.base[e]) * 0.3f;
        o.rise[e] = static_cast<int>(v[e] - det.base[e]);
        det.over[e] = o.rise[e] >= cfg.irRise ? det.over[e] + 1 : 0;
        if (creep && det.over[e] == 0 && v[e] > det.base[e]) det.base[e] += std::min(0.5f, (v[e] - det.base[e]) * 0.1f);
    }
    o.dd = s.dd;
    for (int e = 0; e < 2; ++e) o.eye[e] = det.over[e] >= 2 || o.rise[e] >= 2 * cfg.irRise;
    // Analog theo ánh sáng: nền tối (~5) thì vật ~50 cm đã +50 mà DD vẫn EE (27/11). DD (chủ động) chỉ thấy từ ~26 cm
    // -> chỉ dừng khi DD cũng báo vật 2 mẫu liền.
    det.ddSeen = (s.dd >= 0 && s.dd != 0xEE && s.dd != 0xFF) ? det.ddSeen + 1 : 0;
    o.hit = (o.eye[0] || o.eye[1]) && det.ddSeen >= 2;
    return o;
}

// Đứng yên (mặc định ~1,5 s, giữ frame dừng motor) lấy mức nền hai mắt.
bool calibrateIr(int64_t durUs = 1500000) {
    std::array<int, 32> l{}, r{};
    int n = 0;
    uint32_t last = 0;
    const int64_t start = esp_timer_get_time();
    for (unsigned i = 0; esp_timer_get_time() - start < durUs; ++i) {
        exchange(motorBus, {idleDirection, idleDirection, unusedSlot, unusedSlot}, i % 2);
        const IrSnap s = readIr();
        if (s.seq != last && s.s9 >= 0 && s.sa >= 0 && n < 32) {
            last = s.seq;
            l[n] = s.s9;
            r[n] = s.sa;
            ++n;
        }
        vTaskDelay(1);
    }
    if (n < 3) {
        net::logf("ir baseline fail n=%d\n", n);
        return false;
    }
    std::sort(l.begin(), l.begin() + n);
    std::sort(r.begin(), r.begin() + n);
    det = Detector{};
    det.base[0] = l[n / 2];
    det.base[1] = r[n / 2];
    det.lastCreep = esp_timer_get_time();
    net::logf("ir baseline left=%d right=%d thr=%d n=%d\n", l[n / 2], r[n / 2], cfg.irRise, n);
    return true;
}

// ---- một chuyển động của cả hai bánh ----
struct MoveResult {
    const char* reason;  // time_limit target_reached ir_obstacle stall feedback_lost ir_lost console_stop both_untrusted
    int travel[2];
    bool untrusted[2];
    Obstacle obs;
    bool stopOk;
};

// signL/signR: +1 tiến, -1 lùi theo hướng robot. target>0: dừng khi một bánh tin được đủ số mã.
// watchIr: dừng khi IR thấy vật. balanced: cân bằng bản 2 (chỉ khi hai bánh cùng chiều).
// Quay tại chỗ: hai bánh cùng mã tốc độ, ngược chiều, cân bằng để QUÃNG ĐƯỜNG hai bánh bằng nhau; góc do quãng quyết định.
MoveResult move(const char* name, int signL, int signR, int target, int64_t limitUs, bool watchIr, bool balanced,
                bool learn = false, int baseCode = -1) {
    MoveResult res{"time_limit", {0, 0}, {false, false}, {}, false};
    const int base = baseCode > 0 ? baseCode : cfg.base;
    const bool straight = signL == signR;
    float& learned = straight ? bias0 : (signL < 0 ? biasSpinL : biasSpinR);  // học riêng: thẳng / quay trái / quay phải
    float bias = balanced ? learned : 0.0f;
    const int64_t ctlEvery = straight ? ctlUs : ctlUs / 2;  // quay ~2 s: chỉnh dày hơn
    float acc[2] = {0.0f, 0.0f};
    int code[2] = {base, base};
    auto targetCode = [&](unsigned s) {
        // bù ĐỐI XỨNG: bánh trái +bias/2, bánh phải -bias/2 -> tốc độ trung bình giữ ở mức gốc, không tăng dòng
        // (27/11: bù một phía đẩy bánh phải lên 0x46 khi quay -> ESP32 sụt áp reset=9)
        return base + cfg.trim[s] + (s == 0 ? bias / 2 : -bias / 2);
    };
    auto dither = [&]() {
        for (unsigned s : {0u, 1u}) {
            const float t = targetCode(s);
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
    const maxbus::Commands dirs{direction(0, signL > 0), direction(1, signR > 0), unusedSlot, unusedSlot};
    net::logf("run begin dir=%s code=%02X,%02X bal=%d bias=%.2f target=%d ms=%lld ir=%d\n", name, code[0], code[1],
              balanced, bias, target, static_cast<long long>(limitUs / 1000), watchIr);
    exchange(motorBus, speedFrame(), 0);
    exchange(motorBus, speedFrame(), 1);

    int position[] = {-1, -1}, travel[] = {0, 0}, lastTravel[] = {0, 0};
    unsigned errors[] = {0, 0};
    int64_t firstValid[] = {-1, -1}, zeroSince[] = {-1, -1};
    bool zeroLogged[] = {false, false};
    const int64_t start = esp_timer_get_time();
    int64_t lastMotion[] = {start, start}, moveStart[] = {-1, -1};
    int64_t nextCtl = start + ctlEvery, nextDither = start + ditherUs;
    float biasSum = 0.0f;
    int biasN = 0;
    int64_t timeTargetEnd = 0;  // mất vị trí cả hai bánh: dừng theo thời gian ước tính
    limitUs = std::min(limitUs, maxRunUs * 2);  // đi dạo: đoạn thẳng tối đa 8 s

    for (unsigned i = 0; esp_timer_get_time() - start < limitUs; ++i) {
        char c = 0;
        if (xQueueReceive(cmds, &c, 0) == pdTRUE) {
            res.reason = "console_stop";
            break;
        }
        if (watchIr) {
            if (!irOk) {
                res.reason = "ir_lost";
                break;
            }
            const Obstacle o = detectorUpdate();
            if (o.hit) {
                res.obs = o;
                res.reason = "ir_obstacle";
                break;
            }
        }
        bool sendSpeed = false;
        if (esp_timer_get_time() >= nextDither) {
            nextDither += ditherUs;
            const int o0 = code[0], o1 = code[1];
            dither();
            sendSpeed = code[0] != o0 || code[1] != o1;
        }
        const unsigned slot = i % 2;
        const auto reply = exchange(motorBus, sendSpeed ? speedFrame() : dirs, slot);
        const int64_t now = esp_timer_get_time();
        const bool valid = validPosition(reply);
        if (valid) {
            errors[slot] = 0;
            const int prev = position[slot];
            const int delta = prev >= 0 ? wrapDelta(reply.value, prev) : 0;
            // Motor báo 0 cả một đoạn ở vị trí cố định (27/11: trái sau 08, phải sau 48, mỗi vòng một lần): coi là
            // "chưa biết", giữ vị trí cũ, số thật đầu tiên sau đó cộng theo wrapDelta (±40 mã, < 1 s thì không nhầm vòng).
            const bool zeroGlitch = reply.value == 0 && prev >= 0 && !nearZero(prev);
            if (zeroGlitch) {
                if (zeroSince[slot] < 0) {
                    zeroSince[slot] = now;
                    if (!zeroLogged[slot]) net::logf("position_zero slot=%u prev=%02X (skip)\n", slot, prev);
                    zeroLogged[slot] = true;
                }
                if (now - zeroSince[slot] > 1000000 && !res.untrusted[slot]) {
                    net::logf("position_glitch slot=%u zero for >1 s after %02X\n", slot, prev);
                    res.untrusted[slot] = true;
                }
            } else if (zeroSince[slot] < 0 && magnitude(delta) > maxJumpCodes) {
                if (!res.untrusted[slot]) net::logf("position_glitch slot=%u prev=%02X rx=%02X\n", slot, prev, reply.value);
                res.untrusted[slot] = true;
            } else {
                zeroSince[slot] = -1;
                if (prev >= 0) travel[slot] += delta;
                else firstValid[slot] = now;
                if (prev >= 0 && prev != reply.value) {
                    lastMotion[slot] = now;
                    if (moveStart[slot] < 0) moveStart[slot] = now;
                }
                position[slot] = reply.value;
            }
        } else if (++errors[slot] >= 2) {
            res.reason = "feedback_lost";
            break;
        }
        if (target) {
            // quãng = trung bình hai bánh (bánh mất vị trí thì dùng bánh còn lại); dừng cả hai trong cùng frame
            const int t0 = magnitude(travel[0]), t1 = magnitude(travel[1]);
            const bool u0 = res.untrusted[0], u1 = res.untrusted[1];
            if (!u0 || !u1) {
                const int avg = !u0 && !u1 ? (t0 + t1) / 2 : (!u0 ? t0 : t1);
                if (avg >= target) {
                    res.reason = "target_reached";
                    break;
                }
            } else {
                if (!timeTargetEnd) {
                    const int done = (t0 + t1) / 2;
                    const double secs = (now - start) / 1e6;
                    const double rate = done > 2 && secs > 0.3 ? done / secs : 12.0;  // mã/s, mặc định ~0x43
                    timeTargetEnd = now + static_cast<int64_t>(std::max(0, target - done) / rate * 1e6);
                    net::logf("move %s: lost both positions at %d/%d, finish by time (%.1f codes/s)\n", name, done,
                              target, rate);
                }
                if (now >= timeTargetEnd) {
                    res.reason = "target_time";
                    break;
                }
            }
        }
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
        if (!res.untrusted[slot] && valid && now - lastMotion[slot] > stallUs) {
            net::logf("stall slot=%u still_ms=%lld\n", slot, static_cast<long long>((now - lastMotion[slot]) / 1000));
            res.reason = "stall";
            break;
        }
        if (balanced && now >= nextCtl) {  // đi thẳng và quay: giữ |quãng trái| = |quãng phải|
            nextCtl += ctlEvery;
            const int t0 = magnitude(travel[0]), t1 = magnitude(travel[1]);
            if (!res.untrusted[0] && !res.untrusted[1]) {
                const int e = t0 - t1;
                const float rateDiff = ((t0 - lastTravel[0]) - (t1 - lastTravel[1])) / (ctlEvery / 1e6f);
                const float want = clampf(learned - kCum * e - kRate * rateDiff, learned - maxDev, learned + maxDev);
                bias += clampf(want - bias, -maxStep, maxStep);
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
    res.stopOk = a && b && atStop[0] == atSettle[0] && atStop[1] == atSettle[1];
    res.travel[0] = travel[0];
    res.travel[1] = travel[1];
    double rate[2];
    for (unsigned s : {0u, 1u}) {
        const int64_t from = moveStart[s] >= 0 ? moveStart[s] : start;
        rate[s] = magnitude(travel[s]) / std::max<double>(0.1, (start + ranUs - from) / 1e6);
    }
    const float avgBias = biasN ? biasSum / biasN : bias;
    net::logf("run end dir=%s reason=%s base=%02X trim=%d,%d bal=%d final_code=%02X,%02X ran_ms=%lld travel=%d,%d "
              "drift=0,0 rate=%.1f,%.1f start_ms=%lld,%lld untrusted=%d,%d avg_bias=%.2f stop=%s\n",
              name, res.reason, base, cfg.trim[0], cfg.trim[1], balanced, code[0], code[1],
              static_cast<long long>(ranUs / 1000), magnitude(travel[0]), magnitude(travel[1]), rate[0], rate[1],
              static_cast<long long>(moveStart[0] >= 0 ? (moveStart[0] - start) / 1000 : -1),
              static_cast<long long>(moveStart[1] >= 0 ? (moveStart[1] - start) / 1000 : -1), res.untrusted[0],
              res.untrusted[1], avgBias, res.stopOk ? "ok" : "unconfirmed");
    // học: đi thẳng hết giờ (lệnh f/b), hoặc quay đủ quãng; cả hai bánh đếm được, dừng sạch
    const bool cleanEnd = straight ? !strcmp(res.reason, "time_limit") : !strcmp(res.reason, "target_reached");
    if ((learn || !straight) && balanced && cleanEnd && res.stopOk && !res.untrusted[0] && !res.untrusted[1]) {
        const int e = magnitude(travel[0]) - magnitude(travel[1]);
        const float old = learned;
        learned = clampf(learned + learnRate * (avgBias - learned) - (straight ? 0.02f : 0.04f) * e, -2.0f, 2.0f);
        saveBias();
        net::logf("learn %s=%.2f (was %.2f, avg_bias=%.2f, err=%d)\n", straight ? "b0" : (signL < 0 ? "bsl" : "bsr"), learned, old, avgBias, e);
    }
    return res;
}

bool fatal(const MoveResult& r) {
    return !strcmp(r.reason, "feedback_lost") || !strcmp(r.reason, "ir_lost") || !strcmp(r.reason, "console_stop") ||
           !r.stopOk;
}

// Đứng yên (giữ frame dừng) tới khi có n bộ mẫu IR mới: không quyết định theo số đọc lúc đang quay.
void waitFreshIr(int n) {
    const uint32_t from = readIr().seq;
    const int64_t until = esp_timer_get_time() + 1500000;
    for (unsigned i = 0; readIr().seq < from + n && esp_timer_get_time() < until; ++i) {
        exchange(motorBus, {idleDirection, idleDirection, unusedSlot, unusedSlot}, i % 2);
        vTaskDelay(1);
    }
    det.over[0] = det.over[1] = 0;
    det.ddSeen = 0;
}

// IR hết thấy vật: DD trống, hoặc cả hai mắt dưới nửa ngưỡng. Mắt nhìn ~±30° nên hết thấy = vật ra khỏi góc 30° phía trước.
bool irClear() {
    const IrSnap s = readIr();
    if (s.dd == 0xEE) return true;
    return s.s9 >= 0 && s.sa >= 0 && s.s9 - det.base[0] < cfg.irRise / 2 && s.sa - det.base[1] < cfg.irRise / 2;
}

// ---- đi dạo ----
constexpr int64_t segmentUs = 8000000;  // một đoạn đi thẳng tối đa 8 s (giới hạn của move), hết đoạn thì đi tiếp
constexpr int64_t turnLimitUs = 7000000;
constexpr int turnStepDeg = 30, maxTurnSteps = 12;  // quay từng bước 30°, tối đa một vòng

MoveResult spin(bool left, int deg) {
    net::logf("wander turn=%s deg=%d\n", left ? "left" : "right", deg);
    return move(left ? "spin_left" : "spin_right", left ? -1 : 1, left ? 1 : -1, turnCodes(deg), turnLimitUs, false,
                true, false, cfg.turnBase);
}

void wander() {
    if (!irOk) {
        net::logf("wander refuse: ir not ready\n");
        return;
    }
    mode = "wander";
    net::logf("wander begin s=%d base=%02X thr=%d b0=%.2f\n", cfg.wanderS, cfg.base, cfg.irRise, bias0);
    const char* why = "time_limit";
    unsigned segments = 0, obstacles = 0, stalls = 0, escapes = 0, stuckRun = 0;
    auto noProgress = [](const MoveResult& m) { return !strcmp(m.reason, "stall"); };
    // sau mỗi động tác: lỗi nặng -> dừng; 4 động tác liền không nhúc nhích -> dừng, cần người
    auto ok = [&](const MoveResult& m) {
        if (fatal(m)) {
            why = m.reason;
            return false;
        }
        stuckRun = noProgress(m) ? stuckRun + 1 : 0;
        if (stuckRun >= 4) {
            why = "stuck";
            net::logf("wander STUCK: %u moves without progress, need a person\n", stuckRun);
            return false;
        }
        return true;
    };
    if (!calibrateIr()) {
        why = "no_ir_baseline";
    } else {
        const int64_t start = esp_timer_get_time();
        while (esp_timer_get_time() - start < cfg.wanderS * 1000000LL) {
            ++segments;
            net::logf("wander state=forward segment=%u\n", segments);
            waitFreshIr(2);
            // Hướng mới -> ánh sáng nền khác (27/11: quay về phía đèn/cửa sổ cả hai mắt +20..29, tường còn ~1 m).
            // DD = EE (cảm biến chủ động không thấy vật gần) thì lấy lại nền theo hướng này; DD báo vật thì giữ nền cũ.
            if (segments > 1 && readIr().dd == 0xEE) calibrateIr(600000);
            const MoveResult r = move("forward", 1, 1, 0, segmentUs, true, true);
            if (!ok(r)) break;
            const bool hitIr = !strcmp(r.reason, "ir_obstacle"), hitStall = !strcmp(r.reason, "stall");
            if (!hitIr && !hitStall) continue;  // đi tự do: hết đoạn mà không gặp gì thì đi thẳng tiếp
            hitIr ? ++obstacles : ++stalls;
            net::logf("wander avoid cause=%s side=%s rise=%d,%d dd=%02X\n", r.reason,
                      r.obs.eye[0] && r.obs.eye[1] ? "both" : r.obs.eye[0] ? "left" : r.obs.eye[1] ? "right" : "none",
                      r.obs.rise[0], r.obs.rise[1], r.obs.dd & 0xff);
            // Không có cảm biến sau -> không lùi. Quay tại chỗ về phía xa vật (vật lệch phải -> quay trái), từng bước 30°,
            // đứng lại đọc IR sau mỗi bước; chỉ đi tiếp khi IR hết thấy vật. Kẹt (IR không thấy gì): quay ít nhất 90°.
            bool left = hitIr && r.obs.rise[0] != r.obs.rise[1] ? r.obs.rise[1] > r.obs.rise[0] : (esp_random() & 1);
            const int minSteps = hitStall ? 3 : 1;
            bool clear = false, failed = false;
            for (int step = 1; step <= maxTurnSteps && !clear; ++step) {
                const MoveResult t = spin(left, turnStepDeg);
                if (!ok(t)) {
                    failed = true;
                    break;
                }
                if (noProgress(t)) {  // quay bị vướng (thân/bánh chạm vật): đổi chiều quay
                    ++escapes;
                    left = !left;
                    net::logf("wander escape=spin_stalled -> turn other way\n");
                    continue;
                }
                waitFreshIr(3);
                clear = step >= minSteps && irClear();
                const IrSnap s = readIr();
                net::logf("wander turn step=%d deg=%d rise=%d,%d clear=%d\n", step, step * turnStepDeg,
                          static_cast<int>(s.s9 - det.base[0]), static_cast<int>(s.sa - det.base[1]), clear);
            }
            if (failed) break;
            if (!clear) {
                why = "boxed_in";
                net::logf("wander BOXED IN: obstacle still seen after %d deg, need a person\n", maxTurnSteps * turnStepDeg);
                break;
            }
        }
    }
    stopWheels();
    mode = "idle";
    net::logf("wander end reason=%s segments=%u ir_obstacles=%u stalls=%u escapes=%u\n", why, segments, obstacles, stalls,
              escapes);
}

// ---------------- lệnh ----------------
char otaPath[128];

void printConfig() {
    net::logf("config base=%02X tl=%d tr=%d bal=%d ms=%lld b0=%.2f bsl=%.2f bsr=%.2f wsec=%d thr=%d tbase=%02X\n",
              cfg.base, cfg.trim[0], cfg.trim[1], cfg.balance, static_cast<long long>(cfg.runUs / 1000), bias0, biasSpinL,
              biasSpinR, cfg.wanderS, cfg.irRise, cfg.turnBase);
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
        else if (!strcmp(tok, "wsec")) cfg.wanderS = std::max(5L, std::min(300L, v));
        else if (!strcmp(tok, "thr")) cfg.irRise = std::max(6L, std::min(150L, v));
        else if (!strcmp(tok, "tbase")) cfg.turnBase = clampSpeed(static_cast<int>(v));
        else if (!strcmp(tok, "bsl") || !strcmp(tok, "bsr")) {
            (tok[2] == 'l' ? biasSpinL : biasSpinR) = clampf(strtof(eq + 1, nullptr), -2.0f, 2.0f);
            saveBias();
        } else if (!strcmp(tok, "b0")) {
            bias0 = clampf(strtof(eq + 1, nullptr), -2.0f, 2.0f);
            saveBias();
        }
    }
    printConfig();
}

void handleLine(char* line) {
    if (net::handleWifiLine(line)) return;
    if (strlen(line) == 1 && strchr("fbsdwcqe", line[0])) {
        xQueueOverwrite(cmds, &line[0]);
    } else if (!strncmp(line, "set ", 4)) {
        applySet(line + 4);
    } else if (!strcmp(line, "cfg")) {
        printConfig();
    } else if (!strncmp(line, "ota ", 4)) {
        snprintf(otaPath, sizeof(otaPath), "%s", line + 4);
        const char o = 'o';
        xQueueOverwrite(cmds, &o);
    } else {
        net::logf("unknown command: %s\n", line);
    }
}

void readSerial(void*) {
    char line[128];
    size_t n = 0;
    while (true) {
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(1);  // >= 1 tick (100 Hz): 0 tick làm tác vụ này chiếm CPU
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
    initBus(motorBus);
    initBus(irBus);
    net::onLine = handleLine;
    net::start();
    loadBias();
    if (xTaskCreate(readSerial, "serial", 4096, nullptr, 3, nullptr) != pdPASS) ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    if (xTaskCreatePinnedToCore(irTask, "ir", 4096, nullptr, 4, nullptr, 1) != pdPASS) ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    net::logf("MAX robot | motor 17/18 + IR 15/16 | f b w s c d cfg set ota\n");
    bool ready = discoverMotors();
    for (unsigned retry = 0; !ready && retry < 10; ++retry) {  // motor có thể có điện sau ESP32
        vTaskDelay(pdMS_TO_TICKS(1000));
        ready = discoverMotors();
    }
    motorReady = ready;
    net::logf("ready=%d\n", ready);
    printConfig();
    unsigned idle = 0;
    char extra[48];
    for (;;) {
        char c = 0;
        if (net::otaBusy) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (xQueueReceive(cmds, &c, 0) != pdTRUE) {
            snprintf(extra, sizeof(extra), "ir=%d mode=%s", irOk ? 1 : 0, mode);
            net::heartbeat(ready, extra);
            if (ready) {
                exchange(motorBus, {idleDirection, idleDirection, unusedSlot, unusedSlot}, idle);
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
            ready = discoverMotors();
            motorReady = ready;
            irRediscover = true;
            net::logf("ready=%d\n", ready);
        } else if (c == 'c') {
            calibrateIr();
        } else if (!ready) {
            net::logf("not ready: send d\n");
        } else if (c == 'w') {
            wander();
        } else if (c == 'q' || c == 'e') {
            spin(c == 'q', 90);
        } else {
            move(c == 'f' ? "forward" : "reverse", c == 'f' ? 1 : -1, c == 'f' ? 1 : -1, 0, cfg.runUs, false,
                 cfg.balance, true);
        }
    }
}
