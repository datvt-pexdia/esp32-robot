// MAX Buddy — firmware test servo (cổ / tay kẹp, type 0x01) và mặt LED 8x16 (type 0x06)
// của Meccano M.A.X. Không điều khiển motor: motor trên chuỗi chỉ nhận 0x00 (dừng).
//
// Bus giống max-wheels-phase1: GPIO17 TX open-drain + GPIO18 RX cùng nút DATA phía LV của BSS138.
//
// Nguồn giao thức: MrDreamBot/MeccaChannel (MeccaChannel.cpp, MeccaMaxServoDevice.cpp,
// MeccaMaxFaceDevice.cpp), 01-Meccano-MAX-Control-codes.pdf (tr.5-7), 02-...-starting.pdf (mục 3-4).
//  - Servo: byte vị trí 0x18..0xE8, phản hồi = vị trí hiện tại; LED 0xF0..0xF7 (bit0 R, bit1 G,
//    bit2 B); thả lỏng (LIM) 0xF9; MeccaBrain gửi 0xFA lúc khởi động rồi giữ đúng vị trí đọc được.
//  - Mặt: 4 frame FF 00 FF 00 FF .., rồi ảnh bằng xung riêng: L140 H550 L140, mỗi bit (MSB trước)
//    H280 L140 = 1 / H160 L260 = 0, 16 byte cột + 0xF5 + checksum, kết thúc H550 rồi L.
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
constexpr uint8_t probe = 0xfe;
constexpr uint8_t askType = 0xfc;
constexpr uint8_t operate = 0x00;
constexpr unsigned discoveryRounds = 12;
constexpr int typeServo = 0x01;
constexpr int typeIr = 0x04;
constexpr int typeMotor = 0x05;
constexpr int typeFace = 0x06;
constexpr uint8_t servoMin = 0x18;
constexpr uint8_t servoMax = 0xe8;
constexpr uint8_t servoCenter = 0x80;
constexpr uint8_t servoInit = 0xfa;   // MeccaBrain gửi lúc khởi động servo (PDF 02 mục 4)
constexpr uint8_t servoLim = 0xf9;    // thả lỏng, xoay tay được (PDF 01 tr.5)
constexpr unsigned initFrames = 8;    // số frame đọc vị trí lúc khởi động trước khi giữ
constexpr unsigned colorFrames = 4;   // số frame gửi lệnh màu LED
constexpr int64_t heartbeatUs = 1000000;
constexpr int64_t faceRefreshUs = 500000;

rmt_channel_handle_t tx;
rmt_channel_handle_t rx;
rmt_encoder_handle_t encoder;
QueueHandle_t captures;
QueueHandle_t keys;
std::array<rmt_symbol_word_t, 48> rxSymbols;
int lastPulseCount = -1;
std::array<uint8_t, 6> lastTx{};

void printTx() {
    printf(" tx=");
    for (auto byte : lastTx) printf("%02X", byte);
}

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event, void*) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(captures, &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void initBus() {
    captures = xQueueCreate(1, sizeof(size_t));
    keys = xQueueCreate(16, sizeof(char));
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

const char* typeName(int type) {
    switch (type) {
        case typeServo: return "servo";
        case 0x02: return "led";
        case typeIr: return "ir_sensor";
        case typeMotor: return "motor";
        case typeFace: return "face";
        default: return "none";
    }
}

// Ghép các cặp (mức, µs) thành symbol RMT.
struct SymbolBuilder {
    std::array<rmt_symbol_word_t, 170> s{};
    size_t n = 0;
    bool half = false;
    void add(unsigned level, unsigned us) {
        auto& sym = s[n];
        if (!half) {
            sym.level0 = level;
            sym.duration0 = us;
            half = true;
        } else {
            sym.level1 = level;
            sym.duration1 = us;
            half = false;
            ++n;
        }
    }
    size_t count() const { return n + (half ? 1 : 0); }
};

void transmit(const SymbolBuilder& b) {
    rmt_transmit_config_t txConfig{};
    txConfig.flags.eot_level = 1;  // nhả đường (kéo lên) sau khi phát
    ESP_ERROR_CHECK(rmt_transmit(tx, encoder, b.s.data(), b.count() * sizeof(rmt_symbol_word_t),
                                 &txConfig));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(tx, -1));
}

// Một giao dịch frame 6 byte (2400 8N2) + nhận phản hồi xung. Giống max-wheels-phase1.
maxbus::Reply exchange(const maxbus::Commands& commands, unsigned slot) {
    const auto bytes = maxbus::frame(commands, slot);
    lastTx = bytes;
    SymbolBuilder b;
    for (auto byte : bytes) {
        const unsigned word = (static_cast<unsigned>(byte) << 1) | 0x600;  // start 0, 8 bit, 2 stop
        for (unsigned bit = 0; bit < 11; ++bit) b.add((word >> bit) & 1, 417);
    }
    transmit(b);

    rmt_receive_config_t config{};
    config.signal_range_min_ns = 3000;  // tối đa ~3187 ns (255 tick @80 MHz)
    config.signal_range_max_ns = 5000000;
    xQueueReset(captures);
    using maxbus::Status;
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
    return maxbus::decode(pulses.data(), used);
}

// ---------------------------------------------------------------- mặt LED

struct Pattern {
    const char* name;
    std::array<uint8_t, 16> cols;
};

// Mỗi byte là một cột; bit đầu tiên gửi đi (bit 7) là góc trên-trái nhìn từ phía trước (PDF 01).
const Pattern patterns[] = {
    {"all_off", {}},
    {"all_on", {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                0xff, 0xff}},
    {"checker", {0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55, 0xaa, 0x55,
                 0xaa, 0x55}},
    {"border", {0xff, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81,
                0x81, 0xff}},
    {"corner_first_bit", {0x80}},  // chỉ một LED: cột đầu, bit gửi đầu tiên -> xác định chiều
    {"left_half", {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff}},  // 8 cột đầu sáng
    {"pdf_face", {0xff, 0xcd, 0xb5, 0x95, 0x95, 0xcd, 0xfd, 0xff, 0xff, 0xfd, 0xed, 0xcd, 0xcd, 0xcd,
                  0xed, 0xff}},
};
constexpr int patternCount = sizeof(patterns) / sizeof(patterns[0]);

uint8_t imageChecksum(const uint8_t* data, int count) {
    int cs = 0;
    for (int i = 0; i < count; ++i) cs = (cs + data[i]) % 255;
    return static_cast<uint8_t>(0xff - cs);
}

void showFace(int index) {
    const Pattern& p = patterns[index];
    // MeccaMaxFaceDevice::setImage: 4 frame FF 00 FF 00 FF (mỗi slot hỏi một lần) rồi ảnh.
    const maxbus::Commands pre{0x00, 0xff, 0x00, 0xff};
    for (unsigned slot = 0; slot < 4; ++slot) exchange(pre, slot);

    std::array<uint8_t, 18> image{};
    std::copy(p.cols.begin(), p.cols.end(), image.begin());
    image[16] = 0xf5;
    image[17] = imageChecksum(image.data(), 17);

    SymbolBuilder b;
    b.add(0, 140);  // mở đầu
    b.add(1, 550);
    b.add(0, 140);
    for (auto byte : image) {
        for (int bit = 7; bit >= 0; --bit) {
            if ((byte >> bit) & 1) {
                b.add(1, 280);
                b.add(0, 140);
            } else {
                b.add(1, 160);
                b.add(0, 260);
            }
        }
    }
    b.add(1, 550);  // kết thúc
    b.add(0, 1000);
    transmit(b);
    printf("face pattern=%d name=%s cols=", index, p.name);
    for (auto c : p.cols) printf("%02X", c);
    printf(" checksum=%02X symbols=%u\n", image[17], static_cast<unsigned>(b.count()));
}

// ---------------------------------------------------------------- chuỗi module

struct Chain {
    maxbus::Commands cmd{probe, probe, probe, probe};
    std::array<int, 4> type{-1, -1, -1, -1};
};

Chain discover() {
    puts("discovery begin");
    Chain chain;
    for (unsigned round = 0; round < discoveryRounds; ++round) {
        for (unsigned slot = 0; slot < 4; ++slot) {
            const uint8_t sent = chain.cmd[slot];
            const auto reply = exchange(chain.cmd, slot);
            if (reply.status != maxbus::Status::ok) continue;
            printf("discovery round=%u slot=%u cmd=%02X rx=%02X pulses=%d\n", round, slot, sent,
                   reply.value, lastPulseCount);
            if (sent == probe && reply.value == probe) {
                chain.cmd[slot] = askType;
            } else if (sent == askType && reply.value >= 0x01 && reply.value <= 0x06) {
                chain.type[slot] = reply.value;
                chain.cmd[slot] = operate;
            }
        }
    }
    for (unsigned slot = 0; slot < 4; ++slot) {
        printf("module slot=%u type=%d name=%s\n", slot, chain.type[slot], typeName(chain.type[slot]));
    }
    return chain;
}

struct Servo {
    int pos = -1;           // vị trí đọc được gần nhất, -1 = chưa có
    int target = -1;        // vị trí đang giữ, -1 = đang thả lỏng
    uint8_t limpCode = servoInit;
    unsigned initLeft = initFrames;
    unsigned colorLeft = 0;
    uint8_t color = 0xf0;
    int lastPrinted = -2;
    int64_t lastPrint = 0;
};

const char* colorName(uint8_t c) {
    static const char* names[] = {"off", "red", "green", "yellow", "blue", "magenta", "cyan", "white"};
    return names[c & 7];
}

void readKeys(void*) {
    while (true) {
        const int key = getchar();
        if (key == EOF) clearerr(stdin);
        if (key > ' ' && key < 127) {
            const char input = static_cast<char>(key);
            xQueueSend(keys, &input, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
}  // namespace

extern "C" void app_main() {
    initBus();
    if (xTaskCreate(readKeys, "console", 3072, nullptr, 3, nullptr) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    puts("MAX modules test (servo + face) | d=rediscover | servo: n=chọn k=màu LED g=thả lỏng(F9) "
         "a=thả lỏng(FA) h=giữ [ ]=-/+8 { }=-/+32 c=giữa p=in | face: f=mẫu kế F=refresh | motor chỉ nhận 00");

    for (;;) {
        Chain chain = discover();
        std::array<Servo, 4> servos{};
        int selected = -1;
        int faceSlot = -1;
        for (int slot = 0; slot < 4; ++slot) {
            if (chain.type[slot] == typeServo && selected < 0) selected = slot;
            if (chain.type[slot] == typeFace && faceSlot < 0) faceSlot = slot;
        }
        printf("ready servo_selected=%d face_slot=%d\n", selected, faceSlot);
        int pattern = 0;
        bool faceRefresh = false;
        int64_t lastFace = 0;
        if (faceSlot >= 0) {
            showFace(pattern);
            lastFace = esp_timer_get_time();
        }

        unsigned turn = 0;
        bool rediscover = false;
        while (!rediscover) {
            char key = 0;
            while (xQueueReceive(keys, &key, 0) == pdTRUE) {
                Servo* s = selected >= 0 ? &servos[selected] : nullptr;
                switch (key) {
                    case 'd': rediscover = true; break;
                    case 'n':
                        for (int i = 1; i <= 4; ++i) {
                            const int cand = (selected + i + 4) % 4;
                            if (chain.type[cand] == typeServo) {
                                selected = cand;
                                break;
                            }
                        }
                        printf("servo_selected=%d\n", selected);
                        break;
                    case 'k':
                        if (s) {
                            s->color = static_cast<uint8_t>(0xf0 | ((s->color + 1) & 7));
                            s->colorLeft = colorFrames;
                            printf("servo slot=%d led=%02X color=%s\n", selected, s->color, colorName(s->color));
                        }
                        break;
                    case 'g':
                    case 'a':
                        if (s) {
                            s->target = -1;
                            s->limpCode = key == 'g' ? servoLim : servoInit;
                            printf("servo slot=%d mode=limp code=%02X\n", selected, s->limpCode);
                        }
                        break;
                    case 'h':
                        if (s && s->pos >= 0) {
                            s->target = std::clamp<int>(s->pos, servoMin, servoMax);
                            printf("servo slot=%d mode=hold target=%02X\n", selected, s->target);
                        }
                        break;
                    case '[': case ']': case '{': case '}': case 'c':
                        if (s) {
                            const int base = s->target >= 0 ? s->target : s->pos;
                            if (base < 0 && key != 'c') break;
                            int t = key == 'c' ? servoCenter
                                    : base + (key == '[' ? -8 : key == ']' ? 8 : key == '{' ? -32 : 32);
                            s->target = std::clamp<int>(t, servoMin, servoMax);
                            printf("servo slot=%d mode=hold target=%02X\n", selected, s->target);
                        }
                        break;
                    case 'p':
                        for (int i = 0; i < 4; ++i) {
                            if (chain.type[i] == typeServo) servos[i].lastPrinted = -2;
                        }
                        break;
                    case 'f':
                        if (faceSlot >= 0) {
                            pattern = (pattern + 1) % patternCount;
                            showFace(pattern);
                            lastFace = esp_timer_get_time();
                        }
                        break;
                    case 'F':
                        faceRefresh = !faceRefresh;
                        printf("face_refresh=%d\n", faceRefresh);
                        break;
                    default: break;
                }
            }
            if (rediscover) break;

            // Một frame cho cả chuỗi: servo theo trạng thái, motor 00, slot trống FE.
            maxbus::Commands frame = chain.cmd;
            for (int i = 0; i < 4; ++i) {
                if (chain.type[i] != typeServo) continue;
                Servo& sv = servos[i];
                if (sv.colorLeft > 0) {
                    frame[i] = sv.color;
                } else if (sv.target >= 0) {
                    frame[i] = static_cast<uint8_t>(sv.target);
                } else {
                    frame[i] = sv.limpCode;
                }
            }
            // Hỏi phản hồi luân phiên các servo (mặt/IR/motor không cần đọc ở firmware này).
            int slot = -1;
            for (int i = 0; i < 4 && slot < 0; ++i) {
                const int cand = static_cast<int>((turn + i) % 4);
                if (chain.type[cand] == typeServo) slot = cand;
            }
            ++turn;
            if (slot < 0) {  // không có servo: giữ chuỗi ở 00, làm mới mặt nếu cần
                exchange(frame, 0);
                const int64_t now = esp_timer_get_time();
                if (faceSlot >= 0 && faceRefresh && now - lastFace >= faceRefreshUs) {
                    showFace(pattern);
                    lastFace = now;
                }
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            Servo& sv = servos[slot];
            const auto reply = exchange(frame, static_cast<unsigned>(slot));
            const int64_t now = esp_timer_get_time();
            if (sv.colorLeft > 0) --sv.colorLeft;
            if (reply.status != maxbus::Status::ok) {
                printf("servo slot=%d cmd=%02X status=%s pulses=%d", slot, frame[slot],
                       statusName(reply.status), lastPulseCount);
                printTx();
                putchar('\n');
                continue;
            }
            sv.pos = reply.value;
            if (sv.target < 0 && sv.initLeft > 0 && --sv.initLeft == 0) {
                // Như MeccaBrain: đọc vị trí lúc khởi động rồi giữ đúng chỗ đó (không giật).
                sv.target = std::clamp<int>(sv.pos, servoMin, servoMax);
                printf("servo slot=%d mode=hold target=%02X (giữ vị trí đọc lúc khởi động)\n", slot, sv.target);
            }
            if (sv.pos != sv.lastPrinted || now - sv.lastPrint >= heartbeatUs) {
                printf("servo t_ms=%lld slot=%d sel=%d cmd=%02X pos=%02X(%d) mode=%s target=%d",
                       static_cast<long long>(now / 1000), slot, slot == selected, frame[slot], sv.pos,
                       sv.pos, sv.target >= 0 ? "hold" : "limp", sv.target);
                printTx();
                putchar('\n');
                sv.lastPrinted = sv.pos;
                sv.lastPrint = now;
            }
            vTaskDelay(1);
        }
    }
}
