#include "protocol.h"

#include <algorithm>
#include <array>
#include <cstdio>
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
// Swap these booleans if the bench test shows a different mounting orientation.
constexpr bool forwardCcw[] = {true, false};
constexpr uint8_t runSpeed = 0x44;
constexpr uint8_t stopSpeed = 0x40;
constexpr uint8_t unusedSlot = 0xfe;
// Mã hướng dừng 0x00, như MeccaBrain khi rảnh (PDF 02: FF 00 00 FE FE Cn) và robot-max-controller
// (DIR_STOP). PDF 01 ghi 0x20 cũng dừng, nhưng bench 2026-11-25: bánh phải nhận 0x20 liên tục vẫn
// quay ~30 rpm. Dùng cho bánh không được lệnh chạy, cho STOP và cho frame giữ bus lúc rảnh.
constexpr uint8_t idleDirection = 0x00;
constexpr int64_t runUs = 1500000;
// Phím viết hoa L/R/B: lượt chạy dài để quan sát bánh; vẫn giữ feedback_lost/suspected_stall.
constexpr int64_t longRunUs = 10000000;
// Phím o: cả hai bánh quay đúng 1 vòng (80 mã vị trí) rồi tự dừng từng bánh; giới hạn an toàn 15 s.
constexpr int codesPerRev = 80;
constexpr int64_t revRunUs = 15000000;
// Lượt có đích: còn <= slowZoneCodes thì hạ bánh đó về 0x42 (giảm tốc như rampSpeedTo của code
// tham khảo); còn <= focusCodes thì hỏi vị trí bánh đó mọi frame thay vì luân phiên.
// Lý do: ở 0x44 bánh phải lố 0-3 mã (log 160009/160100); ở 0x42 dừng đúng 0 mã.
constexpr int slowZoneCodes = 8;
// Vùng giảm tốc còn phải >= quãng bánh đi trong slowLeadUs ở tốc độ đo được: ở 0x4F (~40 mã/s, mỗi
// bánh được đọc ~100 ms/lần) vùng 8 mã bị nhảy qua, bánh trái chạm đích ở tốc độ max (log 160608).
constexpr int64_t slowLeadUs = 400000;
constexpr int focusCodes = 4;
constexpr uint8_t slowSpeed = 0x42;
// Hình học (đo bằng thước 2026-11-25, chưa hiệu chuẩn trên sàn): đường kính bánh 80 mm; khoảng cách
// tâm hai bánh = 190 mm (mép ngoài) - 37 mm (bề rộng lốp) = 153 mm.
constexpr int wheelDiameterMm = 80;
constexpr int trackWidthMm = 153;
// Xoay tại chỗ deg độ: mỗi bánh quay deg/360 x T/D vòng, đổi ra mã vị trí, làm tròn.
constexpr int turnCodes(int deg) {
    return (deg * trackWidthMm * codesPerRev + 180 * wheelDiameterMm) / (360 * wheelDiameterMm);
}
constexpr int64_t noMotionUs = 650000;
// Vùng chết quanh mốc 0: motor trả 0 liên tục trên ~7-8 mã (đo 2026-11-25, 600-700 ms ở 0x42).
// Chỉ khi đang đọc 0 mới nới ngưỡng kẹt thành 1,5 x thời gian đi qua zeroZoneCodes ở tốc độ đo
// được của chính bánh đó; ở mọi vị trí khác vẫn dùng noMotionUs.
constexpr int zeroZoneCodes = 8;
constexpr int64_t zeroZoneFallbackUs = 1500000;  // chưa đo được tốc độ (vd. xuất phát ở 0)
constexpr int64_t zeroZoneMaxUs = 2000000;
// Chờ sau STOP rồi đọc lại vị trí để xem bánh còn trôi không (chỉ để log, không phải ngưỡng).
constexpr uint32_t settleMs = 300;

rmt_channel_handle_t tx;
rmt_channel_handle_t rx;
rmt_encoder_handle_t encoder;
QueueHandle_t captures;
QueueHandle_t keys;
std::array<rmt_symbol_word_t, 48> rxSymbols;
// Chẩn đoán lượt nhận gần nhất: -1 = không có cạnh nào (hết 40 ms), còn lại = số xung.
int lastPulseCount = -1;
std::array<maxbus::Pulse, 24> lastPulses{};
std::array<uint8_t, 6> lastTx{};  // 6 byte của frame vừa phát, in vào log để đối chiếu
bool reverse = false;             // phím f: đảo chiều cho các lượt chạy sau
uint8_t speed = runSpeed;         // phím < / >: đổi tốc độ cho các lượt sau, 0x42..0x4F

void printTx() {
    printf(" tx=");
    for (auto byte : lastTx) printf("%02X", byte);
}

void printLastPulses() {
    printf(" pulses=%d", lastPulseCount);
    for (int i = 0; i < lastPulseCount && i < static_cast<int>(lastPulses.size()); ++i) {
        printf(" %c%u", lastPulses[i].high ? 'H' : 'L', lastPulses[i].duration);
    }
}

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event,
                       void*) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(captures, &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void initBus() {
    captures = xQueueCreate(1, sizeof(size_t));
    keys = xQueueCreate(1, sizeof(char));
    configASSERT(captures && keys);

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

maxbus::Reply exchange(const maxbus::Commands& commands, unsigned slot) {
    const auto bytes = maxbus::frame(commands, slot);
    lastTx = bytes;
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
    // The driver owns symbols until TX finishes.
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(tx, -1));

    rmt_receive_config_t config{};
    // Bộ lọc nhiễu RMT tối đa ~3187 ns (255 tick @80 MHz); xung hợp lệ ngắn nhất ~180 us.
    config.signal_range_min_ns = 3000;
    config.signal_range_max_ns = 5000000;
    xQueueReset(captures);
    if (rmt_receive(rx, rxSymbols.data(), sizeof(rxSymbols), &config) != ESP_OK) {
        return {Status::transport_error};
    }

    size_t count = 0;
    lastPulseCount = -1;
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
    lastPulseCount = static_cast<int>(used);
    for (size_t i = 0; i < used && i < lastPulses.size(); ++i) lastPulses[i] = pulses[i];
    return maxbus::decode(pulses.data(), used);
}

bool validPosition(const maxbus::Reply& reply) {
    return reply.status == maxbus::Status::ok && reply.value <= 0x4f;
}

// status=ok nhưng giá trị ngoài 0..0x4F thì báo out_of_range, không coi là vị trí.
const char* replyName(const maxbus::Reply& reply) {
    if (reply.status == maxbus::Status::ok && reply.value > 0x4f) return "out_of_range";
    return statusName(reply.status);
}

// position=0 là vị trí hợp lệ; mất phản hồi luôn in valid=0 position=none.
void printPosition(bool valid, int position) {
    if (valid) printf(" valid=1 position=%d", position);
    else printf(" valid=0 position=none");
}

void printReply(const char* prefix, unsigned slot, uint8_t cmd, const maxbus::Reply& reply) {
    printf("%s slot=%u cmd=%02X status=%s rx=%02X", prefix, slot, cmd, replyName(reply), reply.value);
    printPosition(validPosition(reply), reply.value);
    printTx();
    putchar('\n');
}

// STOP: hướng 0x00 rồi tốc độ 0x40 (xoá tốc độ motor đã nhớ), mỗi loại hỏi lần lượt hai slot.
// Sau đó vòng chính tiếp tục phát 0x00 liên tục (idleTick), không để bus im.
// true khi mọi phản hồi đều là vị trí hợp lệ; positions (nếu có) nhận vị trí cuối của từng slot.
bool stopWheels(const char* phase, int* positions = nullptr) {
    char prefix[40];
    snprintf(prefix, sizeof(prefix), "stop_reply phase=%s", phase);
    bool valid = true;
    for (uint8_t code : {idleDirection, stopSpeed}) {
        for (unsigned slot : {0u, 1u}) {
            const auto reply = exchange({code, code, unusedSlot, unusedSlot}, slot);
            printReply(prefix, slot, code, reply);
            valid = valid && validPosition(reply);
            if (positions) positions[slot] = validPosition(reply) ? reply.value : -1;
        }
    }
    return valid;
}

bool discover() {
    puts("discovery begin");
    maxbus::Commands commands{0xfe, 0xfe, 0xfe, 0xfe};
    for (unsigned slot = 0; slot < 2; ++slot) {
        bool ready = false;
        for (unsigned attempt = 0; attempt < 12 && !ready; ++attempt) {
            const auto reply = exchange(commands, slot);
            printf("discovery slot=%u attempt=%u cmd=%02X status=%s rx=%02X",
                   slot, attempt, commands[slot], statusName(reply.status), reply.value);
            printLastPulses();
            putchar('\n');
            if (reply.status != maxbus::Status::ok) continue;
            if (commands[slot] == 0xfe && reply.value == 0xfe) commands[slot] = 0xfc;
            else if (commands[slot] == 0xfc && reply.value == 0x05) {
                commands[slot] = 0x00;
                ready = true;
            }
        }
        printf("discovery slot=%u result=%s\n", slot, ready ? "ok" : "fail");
        if (!ready) return false;
    }
    // Theo trace "Starting the Motors" (02-Meccano-MAX-command-codes-starting.pdf): sau khi đủ type 05,
    // MeccaBrain gửi FF 00 00 FE FE Cn cho từng slot để đưa motor vào chế độ vận hành.
    for (unsigned round = 0; round < 2; ++round) {
        for (unsigned slot : {0u, 1u}) {
            const auto reply = exchange(commands, slot);
            printf("discovery operate slot=%u cmd=%02X status=%s rx=%02X", slot, commands[slot],
                   statusName(reply.status), reply.value);
            printTx();
            putchar('\n');
        }
    }
    return true;
}

uint8_t direction(unsigned slot, bool forward) {
    return forward == forwardCcw[slot] ? 0x34 : 0x24;
}

void readKeys(void*) {
    while (true) {
        const int key = getchar();
        if (key == EOF) clearerr(stdin);
        if (key == 'l' || key == 'r' || key == 'b' || key == 'L' || key == 'R' || key == 'B' ||
            key == 'o' || key == 'q' || key == 'e' || key == 'Q' || key == 'E' ||
            key == 's' || key == 'd' || key == 'f' || key == '<' || key == '>') {
            const char input = static_cast<char>(key);
            xQueueOverwrite(keys, &input);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Lúc rảnh: phát FF 00 00 FE FE liên tục như MeccaBrain để motor luôn có lệnh dừng, đồng thời
// đọc vị trí. Chỉ in khi vị trí/trạng thái đổi, nên bánh đứng yên thì log im; bánh trôi sẽ hiện ngay.
int idlePosition[] = {-2, -2};  // -2 = chưa có mốc, -1 = phản hồi lỗi

void idleTick(unsigned slot) {
    const auto reply = exchange({idleDirection, idleDirection, unusedSlot, unusedSlot}, slot);
    const int position = validPosition(reply) ? reply.value : -1;
    if (position != idlePosition[slot]) {
        printf("idle slot=%u status=%s rx=%02X", slot, replyName(reply), reply.value);
        printPosition(position >= 0, reply.value);
        putchar('\n');
        idlePosition[slot] = position;
    }
}

void printLast(int position) {
    if (position >= 0) printf("%d", position);
    else printf("none");
}

// Một chuyển động của CẢ HAI bánh. Mọi lệnh (tiến, lùi, xoay, một bánh) đều đi qua run():
// mỗi frame mang lệnh cho cả hai bánh, bắt đầu cùng một frame và dừng cùng một frame (00 00).
struct Motion {
    const char* name;  // forward / reverse / spin_left / spin_right
    int sign[2];       // theo hướng robot: +1 tiến, -1 lùi, 0 đứng yên
    int64_t limitUs;   // thời lượng lượt chạy, hoặc giới hạn an toàn nếu có đích
    int targetCodes;   // 0 = dừng theo thời gian; >0 = mỗi bánh dừng khi quãng của nó đủ số mã
};

Motion motionFor(char key) {
    const int f = reverse ? -1 : 1;  // phím f đảo chiều cho các lệnh tiến/lùi
    const char* line = reverse ? "reverse" : "forward";
    switch (key) {
        case 'l': return {line, {f, 0}, runUs, 0};
        case 'r': return {line, {0, f}, runUs, 0};
        case 'b': return {line, {f, f}, runUs, 0};
        case 'L': return {line, {f, 0}, longRunUs, 0};
        case 'R': return {line, {0, f}, longRunUs, 0};
        case 'B': return {line, {f, f}, longRunUs, 0};
        case 'o': return {line, {f, f}, revRunUs, codesPerRev};
        case 'q': return {"spin_left", {-1, 1}, revRunUs, turnCodes(90)};
        case 'e': return {"spin_right", {1, -1}, revRunUs, turnCodes(90)};
        case 'Q': return {"spin_left", {-1, 1}, revRunUs, turnCodes(180)};
        default:  return {"spin_right", {1, -1}, revRunUs, turnCodes(180)};  // E
    }
}

int magnitude(int v) { return v < 0 ? -v : v; }

void run(char key) {
    const Motion m = motionFor(key);
    bool active[] = {m.sign[0] != 0, m.sign[1] != 0};  // lượt có đích: bánh đủ mã thì thôi active
    // Như robot-max-controller: không giữ/so bánh nào với bánh nào trong lúc chạy (giữ bánh làm
    // chuyển động giật, bench 2026-11-25). Mọi frame vẫn mang lệnh cho cả hai bánh.
    const maxbus::Commands speeds{active[0] ? speed : stopSpeed, active[1] ? speed : stopSpeed,
                                  unusedSlot, unusedSlot};
    maxbus::Commands runDirs{
        active[0] ? direction(0, m.sign[0] > 0) : idleDirection,
        active[1] ? direction(1, m.sign[1] > 0) : idleDirection, unusedSlot, unusedSlot};
    printf("run begin key=%c limit_ms=%lld direction=%s active=%d,%d speed_cmd=%02X,%02X "
           "dir_cmd=%02X,%02X target_codes=%d\n",
           key, static_cast<long long>(m.limitUs / 1000), m.name, active[0], active[1], speeds[0],
           speeds[1], runDirs[0], runDirs[1], m.targetCodes);
    // Theo capture MeccaBrain: đặt tốc độ một lần (motor nhớ tốc độ), rồi phát frame HƯỚNG liên tục.
    // Motor chỉ quay khi còn nhận frame hướng.
    printReply("run speed", 0, speeds[0], exchange(speeds, 0));
    printReply("run speed", 1, speeds[1], exchange(speeds, 1));

    int position[] = {-1, -1};  // -1 = chưa có phản hồi hợp lệ nào trong lượt này
    unsigned errors[] = {0, 0};
    int travel[] = {0, 0};                // quãng đi mở vòng (mã) kể từ mẫu hợp lệ đầu tiên
    int64_t firstValid[] = {-1, -1};      // thời điểm mẫu hợp lệ đầu tiên của lượt
    int startPosition[] = {-1, -1};       // vị trí hợp lệ đầu tiên của lượt
    uint8_t wheelSpeed[] = {speeds[0], speeds[1]};  // tốc độ đang đặt cho từng bánh
    int64_t lastValid[] = {-1, -1};       // thời điểm mẫu hợp lệ gần nhất, để ước lượng tốc độ
    const int64_t start = esp_timer_get_time();
    int64_t lastMotion[] = {start, start};
    const char* reason = "time_limit";
    int faultSlot = -1;

    for (unsigned sample = 0; esp_timer_get_time() - start < m.limitUs; ++sample) {
        char interrupt = 0;
        if (xQueueReceive(keys, &interrupt, 0) == pdTRUE) {
            reason = "console_stop";
            break;
        }
        unsigned slot = sample % 2;
        if (m.targetCodes) {
            bool near[] = {false, false};
            bool slowed = false;
            for (unsigned s : {0u, 1u}) {
                if (!active[s] || firstValid[s] < 0) continue;
                const int remaining = m.targetCodes - magnitude(travel[s]);
                near[s] = remaining <= focusCodes;
                int64_t zone = slowZoneCodes;
                const int64_t ran = lastValid[s] - firstValid[s];
                if (ran > 200000) {  // quãng đi trong slowLeadUs ở tốc độ trung bình đã đo
                    zone = std::max<int64_t>(zone, magnitude(travel[s]) * slowLeadUs / ran);
                }
                if (remaining <= zone && wheelSpeed[s] > slowSpeed) {
                    wheelSpeed[s] = slowSpeed;
                    slowed = true;
                    printf("slowdown slot=%u remaining=%d speed=%02X\n", s, remaining, slowSpeed);
                }
            }
            if (slowed) {  // một frame tốc độ cho cả hai bánh; bánh kia giữ tốc độ đang chạy
                const maxbus::Commands slowFrame{active[0] ? wheelSpeed[0] : stopSpeed,
                                                 active[1] ? wheelSpeed[1] : stopSpeed,
                                                 unusedSlot, unusedSlot};
                printReply("run slow", slot, slowFrame[slot], exchange(slowFrame, slot));
            }
            if (near[0] != near[1]) slot = near[0] ? 0u : 1u;  // hỏi dồn bánh sắp tới đích
        }
        const auto reply = exchange(runDirs, slot);  // một frame, lệnh cho cả hai bánh
        const int64_t now = esp_timer_get_time();
        const bool valid = validPosition(reply);
        const bool changed = valid && position[slot] != reply.value;
        if (valid) {
            errors[slot] = 0;
            if (position[slot] >= 0) {
                // Bước ngắn nhất theo chu kỳ 80 mã, trong khoảng -40..39.
                travel[slot] += ((reply.value - position[slot] + 40) % 80 + 80) % 80 - 40;
            } else {
                firstValid[slot] = now;
                startPosition[slot] = reply.value;
            }
            position[slot] = reply.value;
            lastValid[slot] = now;
            if (changed) lastMotion[slot] = now;
        } else {
            ++errors[slot];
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
        printf("sample key=%c t_ms=%lld slot=%u active=%d cmd=%02X status=%s rx=%02X", key,
               static_cast<long long>((now - start) / 1000), slot, active[slot], runDirs[slot],
               replyName(reply), reply.value);
        printPosition(valid, reply.value);
        printTx();
        printf(" changed=%d errors=%u still_ms=%lld stall_limit_ms=%lld travel=%d\n", changed,
               errors[slot], static_cast<long long>((now - lastMotion[slot]) / 1000),
               static_cast<long long>(stallUs / 1000), travel[slot]);

        // Lượt có đích: mỗi bánh dừng khi CHÍNH NÓ đủ số mã (byte của nó trong frame chung thành 00),
        // bánh kia chạy nốt. Hai bánh chạy lệch tốc độ (~13% ở 0x42) nên dừng chung theo trung bình
        // làm bánh nhanh lố ~5 mã, bánh chậm thiếu (log 155839, người test thấy "quá 1 vòng").
        if (m.targetCodes && active[slot] && valid && magnitude(travel[slot]) >= m.targetCodes) {
            active[slot] = false;
            runDirs[slot] = idleDirection;
            printf("target_reached slot=%u travel=%d start=%d position=%d t_ms=%lld\n", slot,
                   travel[slot], startPosition[slot], position[slot],
                   static_cast<long long>((now - start) / 1000));
            if (!active[0] && !active[1]) {
                reason = "target_reached";
                break;
            }
        }

        const char* fault = nullptr;
        if (active[slot]) {
            if (errors[slot] >= 2) fault = "feedback_lost";
            else if (valid && now - lastMotion[slot] > stallUs) fault = "suspected_stall";
        }
        if (fault) {
            printf("fault slot=%u reason=%s\n", slot, fault);
            reason = fault;
            faultSlot = static_cast<int>(slot);
            break;
        }
        vTaskDelay(1);
    }
    printf("stop reason=%s fault_slot=", reason);
    printLast(faultSlot);
    printf(" before=");
    printLast(position[0]);
    putchar(',');
    printLast(position[1]);
    printf(" travel=%d,%d\n", travel[0], travel[1]);
    // stop_confirmed chỉ khi cả hai slot có phản hồi hợp lệ VÀ vị trí không đổi sau settleMs.
    int atStop[] = {-1, -1};
    int atSettle[] = {-1, -1};
    const bool stopValid = stopWheels("stop", atStop);
    vTaskDelay(pdMS_TO_TICKS(settleMs));
    const bool settleValid = stopWheels("settle", atSettle);
    const bool still[] = {atStop[0] == atSettle[0], atStop[1] == atSettle[1]};
    const char* state = !(stopValid && settleValid) ? "stop_unconfirmed"
                        : (still[0] && still[1])     ? "stop_confirmed"
                                                     : "still_moving";
    printf("run end key=%c reason=%s stop=%s moving=%d,%d\n", key, reason, state, !still[0],
           !still[1]);
}
}

extern "C" void app_main() {
    initBus();
    if (xTaskCreate(readKeys, "console", 3072, nullptr, 3, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    puts("MAX wheels bench | l/r/b=1.5s L/R/B=10s left/right/both f=flip direction s=stop "
         "d=rediscover");
    // Theo đặc tả: kết thúc discovery phải gửi STOP và xác nhận đủ hai slot mới cho chạy.
    bool ready = discover();
    ready = stopWheels("post_discovery") && ready;
    printf("ready=%d\n", ready);
    unsigned idleSlot = 0;
    for (;;) {
        char key = 0;
        // Đã ready thì không chờ: mỗi vòng phát một frame dừng giữ bus (idleTick, ~45 ms/frame).
        if (xQueueReceive(keys, &key, ready ? 0 : pdMS_TO_TICKS(200)) != pdTRUE) {
            if (ready) {
                idleTick(idleSlot);
                idleSlot ^= 1u;
                vTaskDelay(1);
            }
            continue;
        }
        idlePosition[0] = idlePosition[1] = -2;  // sau mỗi lệnh, in lại mốc vị trí lúc rảnh
        if (key == 's') stopWheels("manual");
        else if (key == '<' || key == '>') {
            if (key == '<' && speed > 0x42) --speed;
            if (key == '>' && speed < 0x4f) ++speed;
            printf("speed=%02X\n", speed);
        } else if (key == 'f') {
            reverse = !reverse;
            printf("direction=%s\n", reverse ? "reverse" : "forward");
        } else if (key == 'd') {
            ready = discover();
            ready = stopWheels("post_discovery") && ready;
            printf("ready=%d\n", ready);
        } else if (ready) run(key);
        else puts("not ready: check DATA and power, then press d");
    }
}
