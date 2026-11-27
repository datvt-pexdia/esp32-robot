// MAX wander: robot đi dạo trên sàn, tránh vật cản bằng IR (D9 = mắt trái, DA = mắt phải) và bằng
// phát hiện kẹt bánh (đâm vào vật IR không thấy, ví dụ vật đen). Gặp vật: dừng, lùi, quay tránh.
// Bus: motor GPIO17/18, IR GPIO15/16 (như max-wall-test). Không chạy gì lúc khởi động.
// Phím: w = bắt đầu đi dạo (tối đa wanderUs), s = dừng, m = đo IR tại chỗ, c = lấy lại mức nền, d = dò lại.
#include "protocol.h"

#include <algorithm>
#include <array>
#include <cstdio>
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
// ---- motor (giống max-wheels-phase1 / max-wall-test) ----
constexpr bool forwardCcw[] = {true, false};
constexpr uint8_t driveSpeed = 0x44;  // runSpeed phase1; 0x42 bánh phải không chạy trên sàn
constexpr uint8_t stopSpeed = 0x40;
constexpr uint8_t unusedSlot = 0xfe;
constexpr uint8_t idleDirection = 0x00;
constexpr int64_t noMotionUs = 650000;
constexpr int zeroZoneCodes = 8;
constexpr int64_t zeroZoneFallbackUs = 1500000;
constexpr int64_t zeroZoneMaxUs = 2000000;
constexpr uint32_t settleMs = 300;
constexpr int wheelDiameterMm = 80;
constexpr int trackWidthMm = 153;
constexpr int codesPerRev = 80;
constexpr int turnCodes(int deg) {
    return (deg * trackWidthMm * codesPerRev + 180 * wheelDiameterMm) / (360 * wheelDiameterMm);
}
constexpr int maxJumpCodes = 10;

// ---- đi dạo (đề xuất 2026-11-26, chờ duyệt trên sàn) ----
constexpr int64_t wanderUs = 180000000;      // một lượt đi dạo tối đa 3 phút
constexpr int64_t segmentUs = 8000000;       // đi thẳng tối đa 8 s rồi đổi hướng ngẫu nhiên
constexpr int backCodes = 13;                // lùi ~4 cm sau khi gặp vật
constexpr int64_t backLimitUs = 2000000;
constexpr int64_t turnLimitUs = 6000000;
// IR: vật cản khi một mắt cao hơn mức nền >= irRise trong irConfirm lần đọc liên tiếp, hoặc >= irAbs.
// Sàn ban ngày 26/11: tường 30 cm ~56, 12-15 cm ~74-7A, ~4 cm ~80.
constexpr int irRise = 0x18;
constexpr int irAbs = 0x7a;
constexpr int irConfirm = 2;
constexpr int64_t baseCreepUs = 3000000;     // mức nền chỉ được tăng 1 đơn vị mỗi 3 s (theo ánh sáng)

// ---- IR ----
constexpr uint8_t probe = 0xfe;
constexpr uint8_t askType = 0xfc;
constexpr uint8_t operate = 0x00;
constexpr uint8_t irInit = 0xdf;
constexpr uint8_t irLeft = 0xd9;
constexpr uint8_t irRight = 0xda;  // không dùng E0..EF (module tự reset)

struct Bus {
    const char* name;
    gpio_num_t txPin;
    gpio_num_t rxPin;
    rmt_channel_handle_t tx = nullptr;
    rmt_channel_handle_t rx = nullptr;
    rmt_encoder_handle_t encoder = nullptr;
    QueueHandle_t done = nullptr;
    std::array<rmt_symbol_word_t, 48> symbols{};
};

Bus motorBus{"motor", GPIO_NUM_17, GPIO_NUM_18};
Bus irBus{"ir", GPIO_NUM_15, GPIO_NUM_16};
QueueHandle_t keys;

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

// ---------------- motor ----------------
bool validPosition(const maxbus::Reply& r) { return r.status == maxbus::Status::ok && r.value <= 0x4f; }
int magnitude(int v) { return v < 0 ? -v : v; }
int wrapDelta(int to, int from) { return ((to - from + 40) % 80 + 80) % 80 - 40; }
bool nearZero(int p) { return p <= 3 || p >= 77; }
uint8_t direction(unsigned slot, bool forward) { return forward == forwardCcw[slot] ? 0x34 : 0x24; }

maxbus::Reply motorIdle(unsigned slot) {
    return exchange(motorBus, {idleDirection, idleDirection, unusedSlot, unusedSlot}, slot);
}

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
        printf("motor slot=%u discovery=%s\n", slot, ready ? "ok" : "fail");
        if (!ready) return false;
    }
    for (unsigned round = 0; round < 2; ++round) {
        for (unsigned slot : {0u, 1u}) exchange(motorBus, commands, slot);
    }
    return true;
}

// ---------------- IR ----------------
struct IrChain {
    maxbus::Commands cmd{probe, probe, probe, probe};
    int slot = -1;
};
IrChain ir;

bool discoverIr() {
    ir = IrChain{};
    for (unsigned round = 0; round < 12; ++round) {
        for (unsigned slot = 0; slot < 4; ++slot) {
            const uint8_t sent = ir.cmd[slot];
            const auto reply = exchange(irBus, ir.cmd, slot);
            if (reply.status != maxbus::Status::ok) continue;
            if (sent == probe && reply.value == probe) ir.cmd[slot] = askType;
            else if (sent == askType && reply.value >= 0x01 && reply.value <= 0x06) {
                ir.cmd[slot] = operate;
                if (reply.value == 0x04 && ir.slot < 0) ir.slot = static_cast<int>(slot);
            }
        }
        vTaskDelay(1);
    }
    if (ir.slot < 0) {
        puts("ir discovery=fail");
        return false;
    }
    for (unsigned i = 0; i < 5; ++i) {
        maxbus::Commands f = ir.cmd;
        f[ir.slot] = irInit;
        exchange(irBus, f, ir.slot);
    }
    printf("ir discovery=ok slot=%d\n", ir.slot);
    return true;
}

maxbus::Reply irRead(uint8_t cmd) {
    maxbus::Commands f = ir.cmd;
    f[ir.slot] = cmd;
    return exchange(irBus, f, static_cast<unsigned>(ir.slot));
}

// Mức nền từng mắt: lấy lúc đứng yên (phím c / đầu lượt), trong lúc đi chỉ hạ ngay khi thấy thấp hơn,
// tăng chậm 1 đơn vị mỗi baseCreepUs (theo ánh sáng) để vật tiến lại gần không bị coi là nền.
int base[] = {-1, -1};
int64_t lastCreep = 0;

int median(std::array<int, 32>& v, int n) {
    std::sort(v.begin(), v.begin() + n);
    return v[n / 2];
}

// Đứng yên ~1,5 s đọc D9/DA (xen frame dừng motor). setBase: dùng làm mức nền mới.
bool calibrate(bool setBase) {
    std::array<std::array<int, 32>, 2> vals{};
    int n[] = {0, 0};
    const int64_t start = esp_timer_get_time();
    for (unsigned i = 0; esp_timer_get_time() - start < 1500000; ++i) {
        motorIdle(i % 2);
        const unsigned eye = i % 2;
        const auto r = irRead(eye ? irRight : irLeft);
        if (r.status == maxbus::Status::ok && n[eye] < 32) vals[eye][n[eye]++] = r.value;
        vTaskDelay(1);
    }
    if (n[0] < 3 || n[1] < 3) {
        printf("calibrate fail n=%d,%d\n", n[0], n[1]);
        return false;
    }
    const int left = median(vals[0], n[0]);
    const int right = median(vals[1], n[1]);
    if (setBase) {
        base[0] = left;
        base[1] = right;
        lastCreep = esp_timer_get_time();
    }
    printf("ir %s left=%02X right=%02X base=%02X,%02X trigger_rise=%02X abs=%02X\n",
           setBase ? "baseline" : "measure", left, right, base[0] & 0xff, base[1] & 0xff, irRise, irAbs);
    return true;
}

// ---------------- chuyển động ----------------
struct MoveResult {
    const char* reason;  // target_reached / time_limit / ir_obstacle / stall / feedback_lost / ir_lost / console_stop
    int travel[2];
    bool untrusted[2];
    bool irHit[2];       // mắt nào thấy vật (ir_obstacle)
    int irValue[2];
};

// sign: +1 tiến, -1 lùi cho từng bánh (theo hướng robot). target 0 = chạy tới limitUs.
// watchIr: mỗi 3 frame có 1 lần đọc IR (luân phiên D9/DA), dừng khi thấy vật.
MoveResult move(const char* name, int signL, int signR, int target, int64_t limitUs, bool watchIr) {
    const maxbus::Commands speeds{driveSpeed, driveSpeed, unusedSlot, unusedSlot};
    const maxbus::Commands dirs{direction(0, signL > 0), direction(1, signR > 0), unusedSlot, unusedSlot};
    printf("move begin name=%s dir_cmd=%02X,%02X target=%d limit_ms=%lld ir=%d\n", name, dirs[0], dirs[1],
           target, static_cast<long long>(limitUs / 1000), watchIr);
    exchange(motorBus, speeds, 0);
    exchange(motorBus, speeds, 1);

    MoveResult res{"time_limit", {0, 0}, {false, false}, {false, false}, {-1, -1}};
    int position[] = {-1, -1};
    int lastKnown[] = {-1, -1};
    unsigned errors[] = {0, 0};
    int64_t firstValid[] = {-1, -1};
    int over[] = {0, 0};
    unsigned irErrors = 0;
    unsigned irTurn = 0;
    const int64_t start = esp_timer_get_time();
    int64_t lastMotion[] = {start, start};
    unsigned motorSlot = 0;

    for (unsigned i = 0; esp_timer_get_time() - start < limitUs; ++i) {
        char key = 0;
        if (xQueueReceive(keys, &key, 0) == pdTRUE) {
            res.reason = "console_stop";
            break;
        }
        const int64_t now = esp_timer_get_time();
        if (watchIr && i % 3 == 2) {
            const unsigned eye = irTurn++ % 2;
            const auto r = irRead(eye ? irRight : irLeft);
            if (r.status != maxbus::Status::ok) {
                if (++irErrors >= 4) {
                    res.reason = "ir_lost";
                    break;
                }
                continue;
            }
            irErrors = 0;
            const int v = r.value;
            if (v < base[eye]) base[eye] = v;
            if (now - lastCreep > baseCreepUs) {
                lastCreep = now;
                for (int e = 0; e < 2; ++e) ++base[e];
            }
            const bool high = v - base[eye] >= irRise || v >= irAbs;
            over[eye] = high ? over[eye] + 1 : 0;
            printf("ir t_ms=%lld eye=%c v=%02X base=%02X over=%d\n",
                   static_cast<long long>((now - start) / 1000), eye ? 'R' : 'L', v, base[eye], over[eye]);
            if (over[eye] >= irConfirm) {
                res.reason = "ir_obstacle";
                res.irHit[eye] = true;
                res.irValue[eye] = v;
                break;
            }
            continue;
        }
        const unsigned slot = motorSlot;
        motorSlot ^= 1u;
        const auto reply = exchange(motorBus, dirs, slot);
        const bool valid = validPosition(reply);
        if (valid) {
            errors[slot] = 0;
            const int prev = position[slot] >= 0 ? position[slot] : lastKnown[slot];
            const int delta = prev >= 0 ? wrapDelta(reply.value, prev) : 0;
            const bool zeroGlitch = reply.value == 0 && prev >= 0 && !nearZero(prev);
            if (zeroGlitch || magnitude(delta) > maxJumpCodes) {
                if (!res.untrusted[slot]) printf("position_glitch slot=%u prev=%02X rx=%02X\n", slot, prev, reply.value);
                res.untrusted[slot] = true;
            } else {
                if (position[slot] >= 0) res.travel[slot] += delta;
                else firstValid[slot] = now;
                if (position[slot] != reply.value) lastMotion[slot] = now;
                position[slot] = reply.value;
            }
        } else {
            ++errors[slot];
        }
        if (errors[slot] >= 2) {
            res.reason = "feedback_lost";
            break;
        }
        if (target && !res.untrusted[slot] && valid && magnitude(res.travel[slot]) >= target) {
            res.reason = "target_reached";
            break;
        }
        int64_t stallUs = noMotionUs;
        if (valid && reply.value == 0) {
            const int64_t movingUs = lastMotion[slot] - firstValid[slot];
            const int dist = magnitude(res.travel[slot]);
            int64_t zoneUs = zeroZoneFallbackUs;
            if (firstValid[slot] >= 0 && movingUs >= 300000 && dist >= 4) {
                zoneUs = static_cast<int64_t>(zeroZoneCodes) * 3 * movingUs / (2 * dist);
            }
            stallUs = std::min(std::max(noMotionUs, zoneUs), zeroZoneMaxUs);
        }
        if (!res.untrusted[slot] && valid && now - lastMotion[slot] > stallUs) {
            printf("stall slot=%u still_ms=%lld\n", slot, static_cast<long long>((now - lastMotion[slot]) / 1000));
            res.reason = "stall";
            break;
        }
        if (res.untrusted[0] && res.untrusted[1] && target) {
            res.reason = "both_untrusted";  // không đếm được quãng: dừng thay vì chạy tới giới hạn
            break;
        }
        vTaskDelay(1);
    }
    const bool stopped = stopWheels();
    vTaskDelay(pdMS_TO_TICKS(settleMs));
    int settle[] = {-1, -1};
    const bool settled = stopWheels(settle);
    printf("move end name=%s reason=%s travel=%d,%d untrusted=%d,%d ir_hit=%d,%d stop=%s\n", name, res.reason,
           res.travel[0], res.travel[1], res.untrusted[0], res.untrusted[1], res.irHit[0], res.irHit[1],
           stopped && settled ? "ok" : "unconfirmed");
    if (!(stopped && settled)) res.reason = "feedback_lost";
    return res;
}

bool fatal(const MoveResult& r) {
    return !strcmp(r.reason, "feedback_lost") || !strcmp(r.reason, "ir_lost") ||
           !strcmp(r.reason, "console_stop");
}

// Quay tại chỗ deg độ, left = true quay trái (bánh trái lùi, bánh phải tiến).
MoveResult spin(bool left, int deg) {
    printf("turn %s deg=%d codes=%d\n", left ? "left" : "right", deg, turnCodes(deg));
    return move(left ? "spin_left" : "spin_right", left ? -1 : 1, left ? 1 : -1, turnCodes(deg), turnLimitUs,
                false);
}

int randomRange(int lo, int hi) { return lo + static_cast<int>(esp_random() % static_cast<uint32_t>(hi - lo + 1)); }

void wander() {
    puts("wander begin");
    if (!calibrate(true)) {
        puts("wander end reason=no_ir");
        return;
    }
    unsigned obstacles = 0, stalls = 0, segments = 0;
    const char* why = "time_limit";
    const int64_t start = esp_timer_get_time();
    while (esp_timer_get_time() - start < wanderUs) {
        ++segments;
        MoveResult r = move("forward", 1, 1, 0, segmentUs, true);
        if (fatal(r)) {
            why = r.reason;
            break;
        }
        bool turnLeft;
        int deg;
        if (!strcmp(r.reason, "ir_obstacle") || !strcmp(r.reason, "stall")) {
            const bool stall = !strcmp(r.reason, "stall");
            stall ? ++stalls : ++obstacles;
            const MoveResult b = move("back", -1, -1, backCodes, backLimitUs, false);
            if (fatal(b)) {
                why = b.reason;
                break;
            }
            if (stall) {  // vật IR không thấy: quay đầu
                turnLeft = esp_random() & 1;
                deg = randomRange(150, 180);
            } else {      // mắt trái thấy -> quay phải, và ngược lại
                turnLeft = r.irHit[1];
                deg = randomRange(70, 120);
            }
            printf("avoid cause=%s side=%s turn=%s deg=%d\n", r.reason, r.irHit[0] ? "left" : r.irHit[1] ? "right" : "none",
                   turnLeft ? "left" : "right", deg);
        } else {          // đi đủ segmentUs: đổi hướng ngẫu nhiên cho có vẻ "dạo"
            turnLeft = esp_random() & 1;
            deg = randomRange(30, 90);
        }
        const MoveResult t = spin(turnLeft, deg);
        if (fatal(t)) {
            why = t.reason;
            break;
        }
    }
    stopWheels();
    printf("wander end reason=%s segments=%u ir_obstacles=%u stalls=%u time_s=%lld\n", why, segments, obstacles,
           stalls, static_cast<long long>((esp_timer_get_time() - start) / 1000000));
}

void readKeys(void*) {
    while (true) {
        const int key = getchar();
        if (key == EOF) clearerr(stdin);
        if (key == 'w' || key == 's' || key == 'm' || key == 'c' || key == 'd') {
            const char input = static_cast<char>(key);
            xQueueOverwrite(keys, &input);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
}  // namespace

extern "C" void app_main() {
    keys = xQueueCreate(1, sizeof(char));
    configASSERT(keys);
    initBus(motorBus);
    initBus(irBus);
    if (xTaskCreate(readKeys, "console", 3072, nullptr, 3, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    printf("MAX wander | w=wander s=stop m=measure c=baseline d=rediscover | speed=%02X rise=%02X abs=%02X "
           "back=%d codes segment_s=%lld max_s=%lld\n",
           driveSpeed, irRise, irAbs, backCodes, static_cast<long long>(segmentUs / 1000000),
           static_cast<long long>(wanderUs / 1000000));
    bool ready = discoverMotors();
    ready = stopWheels() && ready;
    bool irOk = discoverIr();
    printf("ready=%d ir=%d\n", ready, irOk);
    if (irOk) calibrate(true);
    unsigned idleSlot = 0;
    for (;;) {
        char key = 0;
        if (xQueueReceive(keys, &key, 0) != pdTRUE) {
            if (ready) {
                motorIdle(idleSlot);
                idleSlot ^= 1u;
            }
            vTaskDelay(pdMS_TO_TICKS(ready ? 1 : 200));
            continue;
        }
        if (key == 's') {
            stopWheels();
            puts("stopped");
        } else if (key == 'd') {
            ready = discoverMotors();
            ready = stopWheels() && ready;
            irOk = discoverIr();
            printf("ready=%d ir=%d\n", ready, irOk);
        } else if (key == 'm' && irOk) {
            calibrate(false);
        } else if (key == 'c' && irOk) {
            calibrate(true);
        } else if (key == 'w') {
            if (!ready || !irOk) puts("not ready: press d");
            else wander();
        }
    }
}
