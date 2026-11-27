// MAX wall test: robot trên sàn, lùi/tiến từng bước ngắn trước tường, sau mỗi bước đứng yên và đo IR.
// Hai bus riêng: motor GPIO17/18 (như max-wheels-phase1), IR GPIO15/16 (như max-ir-test).
// Phím: k = lùi 1 bước, j = tiến 1 bước (về phía tường), m = chỉ đo, s = dừng, d = dò lại.
// Không có chuyển động nào lúc khởi động. Mốc 0 = vị trí lúc bật board (robot sát tường).
#include "protocol.h"

#include <algorithm>
#include <array>
#include <cstdio>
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
// Motor: giống max-wheels-phase1 (đã xác nhận trên bench 2026-11-25).
constexpr bool forwardCcw[] = {true, false};
constexpr uint8_t stopSpeed = 0x40;
constexpr uint8_t unusedSlot = 0xfe;
constexpr uint8_t idleDirection = 0x00;
constexpr uint8_t stepSpeed = 0x44;  // = runSpeed của phase1 (duyệt 2026-11-26: 0x42 bánh phải yếu trên sàn)
constexpr int64_t noMotionUs = 650000;
constexpr int zeroZoneCodes = 8;
constexpr int64_t zeroZoneFallbackUs = 1500000;
constexpr int64_t zeroZoneMaxUs = 2000000;
constexpr int codesPerRev = 80;
constexpr int mmPerRev = 251;  // bánh 80 mm
constexpr uint32_t settleMs = 300;

// Bước đo (duyệt 2026-11-26): ~2 cm/bước, lùi tối đa 20 cm tính từ mốc bật board.
constexpr int stepCodes = 6;                 // 6 x 251/80 = ~19 mm
constexpr int64_t stepLimitUs = 1200000;     // giới hạn thời gian mỗi bước (vùng chết 0 làm đếm thiếu)
constexpr int maxBackCodes = 63;             // 63 mã = ~198 mm
constexpr int minGapCodes = 6;               // tiến không về gần mốc tường hơn ~2 cm
constexpr int nearAnalog = 0x80;             // D9/DA >= 80 (~5 cm) thì không cho tiến
constexpr int64_t measureUs = 1500000;

// IR
constexpr uint8_t probe = 0xfe;
constexpr uint8_t askType = 0xfc;
constexpr uint8_t operate = 0x00;
constexpr uint8_t irInit = 0xdf;
constexpr std::array<uint8_t, 3> irCmds{0xdd, 0xd9, 0xda};  // không dùng E0..EF (module tự reset)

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

const char* statusName(maxbus::Status status) {
    switch (status) {
        case maxbus::Status::ok: return "ok";
        case maxbus::Status::no_reply: return "no_reply";
        case maxbus::Status::bad_pulse: return "bad_pulse";
        case maxbus::Status::incomplete: return "incomplete";
        case maxbus::Status::transport_error: return "transport_error";
    }
    return "unknown";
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

maxbus::Reply motorIdle(unsigned slot) {
    return exchange(motorBus, {idleDirection, idleDirection, unusedSlot, unusedSlot}, slot);
}

bool stopWheels(const char* phase, int* positions = nullptr) {
    bool valid = true;
    for (uint8_t code : {idleDirection, stopSpeed}) {
        for (unsigned slot : {0u, 1u}) {
            const auto reply = exchange(motorBus, {code, code, unusedSlot, unusedSlot}, slot);
            printf("stop_reply phase=%s slot=%u cmd=%02X status=%s rx=%02X\n", phase, slot, code,
                   statusName(reply.status), reply.value);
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

uint8_t direction(unsigned slot, bool forward) { return forward == forwardCcw[slot] ? 0x34 : 0x24; }
int magnitude(int v) { return v < 0 ? -v : v; }

struct StepResult {
    const char* reason;
    int travel[2];
    bool stopConfirmed;
    bool untrusted[2];  // bánh có vị trí bất thường trong bước này: không dùng travel của nó
};

// Bench sàn 2026-11-26: motor đôi khi báo 00 giữa chừng (1C -> 00 suốt hơn một bước, rồi 04...),
// làm bộ đếm nhảy 27-31 mã. Vị trí 00 khi trước đó không ở gần 0, hoặc nhảy > maxJumpCodes giữa hai
// lần đọc liền nhau (~100 ms, ~2 mã ở 0x44), thì coi bánh đó không tin được cho tới hết bước.
constexpr int maxJumpCodes = 10;
int lastKnown[] = {-1, -1};  // vị trí lúc dừng của bước trước
int wrapDelta(int to, int from) { return ((to - from + 40) % 80 + 80) % 80 - 40; }
bool nearZero(int p) { return p <= 3 || p >= 77; }

// Một bước cả hai bánh cùng chiều, mỗi bánh tự dừng khi đủ stepCodes (như phím o của phase1),
// giới hạn stepLimitUs, dừng khi mất phản hồi / nghi kẹt / có phím.
StepResult step(bool forward) {
    bool active[] = {true, true};
    const maxbus::Commands speeds{stepSpeed, stepSpeed, unusedSlot, unusedSlot};
    maxbus::Commands dirs{direction(0, forward), direction(1, forward), unusedSlot, unusedSlot};
    printf("step begin direction=%s speed=%02X dir_cmd=%02X,%02X target_codes=%d limit_ms=%lld\n",
           forward ? "forward" : "reverse", stepSpeed, dirs[0], dirs[1], stepCodes,
           static_cast<long long>(stepLimitUs / 1000));
    exchange(motorBus, speeds, 0);
    exchange(motorBus, speeds, 1);

    int position[] = {-1, -1};
    unsigned errors[] = {0, 0};
    StepResult result{"time_limit", {0, 0}, false, {false, false}};
    int64_t firstValid[] = {-1, -1};
    const int64_t start = esp_timer_get_time();
    int64_t lastMotion[] = {start, start};

    for (unsigned sample = 0; esp_timer_get_time() - start < stepLimitUs; ++sample) {
        char key = 0;
        if (xQueueReceive(keys, &key, 0) == pdTRUE) {
            result.reason = "console_stop";
            break;
        }
        const unsigned slot = sample % 2;
        const auto reply = exchange(motorBus, dirs, slot);
        const int64_t now = esp_timer_get_time();
        const bool valid = validPosition(reply);
        if (valid) {
            errors[slot] = 0;
            const int prev = position[slot] >= 0 ? position[slot] : lastKnown[slot];
            const int delta = prev >= 0 ? wrapDelta(reply.value, prev) : 0;
            const bool zeroGlitch = reply.value == 0 && prev >= 0 && !nearZero(prev);
            if (zeroGlitch || magnitude(delta) > maxJumpCodes) {
                if (!result.untrusted[slot]) {
                    printf("position_glitch slot=%u prev=%02X rx=%02X\n", slot, prev, reply.value);
                }
                result.untrusted[slot] = true;
            } else {
                if (position[slot] >= 0) result.travel[slot] += delta;
                else firstValid[slot] = now;
                if (position[slot] != reply.value) lastMotion[slot] = now;
                position[slot] = reply.value;
            }
        } else {
            ++errors[slot];
        }
        int64_t stallUs = noMotionUs;
        if (valid && reply.value == 0) {
            const int64_t movingUs = lastMotion[slot] - firstValid[slot];
            const int dist = magnitude(result.travel[slot]);
            int64_t zoneUs = zeroZoneFallbackUs;
            if (firstValid[slot] >= 0 && movingUs >= 300000 && dist >= 4) {
                zoneUs = static_cast<int64_t>(zeroZoneCodes) * 3 * movingUs / (2 * dist);
            }
            stallUs = std::min(std::max(noMotionUs, zoneUs), zeroZoneMaxUs);
        }
        printf("sample t_ms=%lld slot=%u active=%d status=%s rx=%02X travel=%d\n",
               static_cast<long long>((now - start) / 1000), slot, active[slot],
               statusName(reply.status), reply.value, result.travel[slot]);
        // Như robot-max-controller: dừng CẢ HAI bánh trong cùng frame khi bánh nào đủ stepCodes trước
        // (2026-11-26: dừng từng bánh làm robot lệch vì bánh phải ở vùng chết 0 báo travel=0).
        if (!result.untrusted[slot] && valid && magnitude(result.travel[slot]) >= stepCodes) {
            result.reason = "target_reached";
            break;
        }
        const char* fault = nullptr;
        if (result.untrusted[0] && result.untrusted[1]) fault = "both_untrusted";
        else if (active[slot]) {
            if (errors[slot] >= 2) fault = "feedback_lost";
            else if (!result.untrusted[slot] && valid && now - lastMotion[slot] > stallUs) {
                fault = "suspected_stall";
            }
        }
        if (fault) {
            printf("fault slot=%u reason=%s\n", slot, fault);
            result.reason = fault;
            break;
        }
        vTaskDelay(1);
    }
    int atStop[] = {-1, -1};
    int atSettle[] = {-1, -1};
    const bool a = stopWheels("stop", atStop);
    vTaskDelay(pdMS_TO_TICKS(settleMs));
    const bool b = stopWheels("settle", atSettle);
    // Bánh còn trôi trong lúc dừng thì cộng vào quãng đi.
    for (unsigned s : {0u, 1u}) {
        if (!result.untrusted[s] && atSettle[s] >= 0 && position[s] >= 0) {
            const int drift = wrapDelta(atSettle[s], position[s]);
            if (magnitude(drift) <= maxJumpCodes && !(atSettle[s] == 0 && !nearZero(position[s]))) {
                result.travel[s] += drift;
            } else {
                result.untrusted[s] = true;
            }
        }
        lastKnown[s] = atSettle[s];
    }
    result.stopConfirmed = a && b && atStop[0] == atSettle[0] && atStop[1] == atSettle[1];
    printf("step end reason=%s travel=%d,%d untrusted=%d,%d stop=%s\n", result.reason,
           result.travel[0], result.travel[1], result.untrusted[0], result.untrusted[1],
           result.stopConfirmed ? "stop_confirmed" : "stop_unconfirmed");
    return result;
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

// Quãng một bước theo bánh tin được (lấy bánh đi nhiều hơn); không bánh nào tin được thì đếm dư.
int stepTravel(const StepResult& r) {
    int t = -1;
    for (unsigned s : {0u, 1u}) {
        if (!r.untrusted[s]) t = std::max(t, magnitude(r.travel[s]));
    }
    return t < 0 ? stepCodes + 2 : t;
}

volatile int pendingBackMm = -1;  // phím pNNN: đặt lại quãng đã lùi theo thước (mm)
int lastD9 = 0, lastDA = 0;
int backCodes = 0;  // quãng đã lùi so với mốc bật board (mã vị trí, lấy bánh đi nhiều hơn)
unsigned stepCount = 0;

int median(std::array<uint8_t, 64>& v, int n) {
    if (n == 0) return -1;
    std::sort(v.begin(), v.begin() + n);
    return v[n / 2];
}

// Đứng yên measureUs: xen kẽ frame dừng motor (giữ bus motor) và đọc IR DD/D9/DA.
void measure(const char* label) {
    std::array<std::array<uint8_t, 64>, 3> vals{};
    int n[3] = {0, 0, 0};
    unsigned errors = 0;
    std::array<int, 256> ddCount{};
    const int64_t start = esp_timer_get_time();
    for (unsigned i = 0; esp_timer_get_time() - start < measureUs; ++i) {
        motorIdle(i % 2);
        if (ir.slot < 0) continue;
        const unsigned c = i % irCmds.size();
        const auto r = irRead(irCmds[c]);
        if (r.status != maxbus::Status::ok) {
            ++errors;
            continue;
        }
        if (c == 0) {
            if (r.value == 0xff) continue;  // DD đầu tiên sau DF
            ++ddCount[r.value];
        }
        if (n[c] < 64) vals[c][n[c]++] = r.value;
        vTaskDelay(1);
    }
    int ddMode = -1, ddMax = 0;
    for (int v = 0; v < 256; ++v) {
        if (ddCount[v] > ddMax) {
            ddMax = ddCount[v];
            ddMode = v;
        }
    }
    int lo[3], hi[3];
    for (int c = 0; c < 3; ++c) {
        lo[c] = n[c] ? *std::min_element(vals[c].begin(), vals[c].begin() + n[c]) : -1;
        hi[c] = n[c] ? *std::max_element(vals[c].begin(), vals[c].begin() + n[c]) : -1;
    }
    const int d9 = median(vals[1], n[1]);
    const int da = median(vals[2], n[2]);
    lastD9 = d9;
    lastDA = da;
    printf("wall %s step=%u back_codes=%d back_mm=%d DD=%02X(%d/%d) D9=%02X(%02X-%02X) "
           "DA=%02X(%02X-%02X) ir_err=%u\n",
           label, stepCount, backCodes, backCodes * mmPerRev / codesPerRev, ddMode & 0xff, ddMax,
           n[0], d9 & 0xff, lo[1] & 0xff, hi[1] & 0xff, da & 0xff, lo[2] & 0xff, hi[2] & 0xff,
           errors);
    if (ir.slot >= 0 && n[0] + n[1] + n[2] == 0) {
        puts("ir lost, rediscover");
        discoverIr();
    }
}

void readKeys(void*) {
    while (true) {
        const int key = getchar();
        if (key == EOF) clearerr(stdin);
        if (key == 'p') {
            int mm = 0, digits = 0;
            while (digits < 3) {
                const int c = getchar();
                if (c == EOF) {
                    clearerr(stdin);
                    vTaskDelay(pdMS_TO_TICKS(10));
                    continue;
                }
                if (c < '0' || c > '9') break;
                mm = mm * 10 + (c - '0');
                ++digits;
            }
            if (digits == 3) {
                pendingBackMm = mm;
                const char input = 'p';
                xQueueOverwrite(keys, &input);
            }
        } else if (key == 'k' || key == 'j' || key == 'm' || key == 's' || key == 'd') {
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
    printf("MAX wall test | k=back step j=forward step m=measure s=stop d=rediscover | step=%d codes "
           "max_back=%d codes (%d mm) speed=%02X\n",
           stepCodes, maxBackCodes, maxBackCodes * mmPerRev / codesPerRev, stepSpeed);
    bool ready = discoverMotors();
    ready = stopWheels("post_discovery") && ready;
    const bool irOk = discoverIr();
    printf("ready=%d ir=%d\n", ready, irOk);
    if (irOk) measure("start");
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
            stopWheels("manual");
        } else if (key == 'd') {
            ready = discoverMotors();
            ready = stopWheels("post_discovery") && ready;
            printf("ready=%d ir=%d\n", ready, discoverIr());
        } else if (key == 'p') {
            backCodes = (pendingBackMm * codesPerRev + mmPerRev / 2) / mmPerRev;
            printf("set back_mm=%d back_codes=%d\n", pendingBackMm, backCodes);
        } else if (key == 'm') {
            measure("measure");
        } else if (!ready) {
            puts("not ready: press d");
        } else if (key == 'k') {
            if (backCodes + stepCodes > maxBackCodes) {
                printf("refuse back: back_codes=%d + %d > %d\n", backCodes, stepCodes, maxBackCodes);
                continue;
            }
            const auto r = step(false);
            backCodes += stepTravel(r);
            ++stepCount;
            measure("after_back");
            if (!r.stopConfirmed || strcmp(r.reason, "target_reached") != 0) {
                puts("step not clean: check robot before next step");
            }
        } else if (key == 'j') {
            if (backCodes - stepCodes < minGapCodes) {
                printf("refuse forward: back_codes=%d too close to wall mark\n", backCodes);
                continue;
            }
            if (lastD9 >= nearAnalog || lastDA >= nearAnalog) {
                printf("refuse forward: D9=%02X DA=%02X >= %02X\n", lastD9, lastDA, nearAnalog);
                continue;
            }
            const auto r = step(true);
            backCodes -= stepTravel(r);
            ++stepCount;
            measure("after_forward");
            if (!r.stopConfirmed || strcmp(r.reason, "target_reached") != 0) {
                puts("step not clean: check robot before next step");
            }
        }
    }
}
