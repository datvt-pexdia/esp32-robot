// MAX Buddy â€” firmware test cáº£m biáº¿n khoáº£ng cÃ¡ch IR cá»§a Meccano M.A.X. (smart module type 0x04).
//
// KhÃ´ng Ä‘iá»u khiá»ƒn motor: má»i motor trÃªn chuá»—i chá»‰ nháº­n 0x00 (dá»«ng) liÃªn tá»¥c.
// Bus giá»‘ng max-wheels-phase1: GPIO17 TX open-drain + GPIO18 RX cÃ¹ng má»™t nÃºt DATA phÃ­a LV BSS138.
//
// ChÆ°a cÃ³ driver IR nÃ o Ä‘Ã£ kiá»ƒm chá»©ng, nÃªn firmware thá»­ Ä‘Æ°á»£c 3 cÃ¡ch Ä‘á»c (phÃ­m 1/2/3, m = káº¿ tiáº¿p):
//  1 forum: Arduino forum "Meccano MAX and Arduino": MeccaBrain gá»­i DF lÃºc khá»Ÿi Ä‘á»™ng (tráº£ 00), rá»“i DD.
//           Byte tráº£ vá»: 4 bit cao = máº¯t trÃ¡i, 4 bit tháº¥p = máº¯t pháº£i; sá»‘ lá»›n hÆ¡n = váº­t xa hÆ¡n.
//           Äo thá»­ trÃªn diá»…n Ä‘Ã n: 0x22 ~ 50 mm, 0x66 ~ 100 mm, 0xAA ~ 150 mm.
//  2 pdf:   01-Meccano-MAX-Control-codes.pdf: chá»‰ gá»­i DD (khÃ´ng nÃ³i tá»›i DF); má»—i ná»­a byte 0 (gáº§n)
//           ... 0xD (~2 m), ~12 mm má»—i bÆ°á»›c. PDF 02 chá»‰ ghi láº¡i pháº§n discovery (loáº¡i 04).
//  3 mc:    MrDreamBot/MeccaChannel MeccaMaxIRDevice: gá»­i A0, cáº£ byte lÃ  má»™t giÃ¡ trá»‹,
//           mm ~ 962 - 6.75 * byte. TÃ¡c giáº£ ghi "not working yet", chá»‰ Ä‘á»ƒ so sÃ¡nh.
// Discovery chung: FE -> FE (cÃ³ module), FC -> mÃ£ loáº¡i (04 = IR, 05 = motor), rá»“i byte 00.
#include "protocol.h"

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
constexpr gpio_num_t txPin = GPIO_NUM_15;
constexpr gpio_num_t rxPin = GPIO_NUM_16;
constexpr uint8_t probe = 0xfe;
constexpr uint8_t askType = 0xfc;
constexpr uint8_t operate = 0x00;     // motor: dá»«ng; module Ä‘Ã£ nháº­n diá»‡n: cháº¿ Ä‘á»™ váº­n hÃ nh
constexpr uint8_t irInit = 0xdf;      // MeccaBrain gá»­i lÃºc khá»Ÿi Ä‘á»™ng IR
constexpr uint8_t irRead = 0xdd;      // lá»‡nh Ä‘á»c khoáº£ng cÃ¡ch (forum, PDF 01)
constexpr uint8_t irReadMc = 0xa0;    // lá»‡nh Ä‘á»c theo MeccaChannel
constexpr uint8_t typeIr = 0x04;

struct ReadMode {
    const char* name;
    bool init;     // gá»­i DF trÆ°á»›c khi Ä‘á»c
    uint8_t read;  // byte lá»‡nh Ä‘á»c
    bool nibbles;  // byte tráº£ vá» = 2 ná»­a trÃ¡i/pháº£i
};
constexpr std::array<ReadMode, 3> modes{{
    {"forum", true, irRead, true},
    {"pdf", false, irRead, true},
    {"mc", false, irReadMc, false},
}};
constexpr unsigned discoveryRounds = 12;
constexpr unsigned irInitFrames = 5;
constexpr int64_t heartbeatUs = 1000000;  // in láº¡i giÃ¡ trá»‹ Ã­t nháº¥t má»—i 1 s dÃ¹ khÃ´ng Ä‘á»•i
constexpr unsigned mmPerStepX10 = 125;    // ~12,5 mm/bÆ°á»›c, Æ°á»›c lÆ°á»£ng tá»« 3 Ä‘iá»ƒm Ä‘o trÃªn diá»…n Ä‘Ã n

rmt_channel_handle_t tx;
rmt_channel_handle_t rx;
rmt_encoder_handle_t encoder;
QueueHandle_t captures;
QueueHandle_t keys;
std::array<rmt_symbol_word_t, 48> rxSymbols;
int lastPulseCount = -1;
std::array<maxbus::Pulse, 24> lastPulses{};
std::array<uint8_t, 6> lastTx{};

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

bool IRAM_ATTR captured(rmt_channel_handle_t, const rmt_rx_done_event_data_t* event, void*) {
    BaseType_t wake = pdFALSE;
    xQueueSendFromISR(captures, &event->num_symbols, &wake);
    return wake == pdTRUE;
}

void pinCheck() {
    gpio_config_t io{};
    io.pin_bit_mask = (1ULL << txPin) | (1ULL << rxPin);
    io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io);
    gpio_set_level(rxPin, 1);
    gpio_set_level(txPin, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    int idle = gpio_get_level(rxPin);
    gpio_set_level(txPin, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    int low = gpio_get_level(rxPin);
    gpio_set_level(txPin, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    int back = gpio_get_level(rxPin);
    printf("pincheck tx=%d rx=%d idle=%d tx_low=%d release=%d\n", txPin, rxPin, idle, low, back);
    gpio_reset_pin(txPin);
    gpio_reset_pin(rxPin);
}

void initBus() {
    pinCheck();
    captures = xQueueCreate(1, sizeof(size_t));
    keys = xQueueCreate(8, sizeof(uint16_t));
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
        case 0x01: return "servo";
        case 0x02: return "led";
        case 0x04: return "ir_sensor";
        case 0x05: return "motor";
        case 0x06: return "face";
        default: return "unknown";
    }
}

// Má»™t giao dá»‹ch: phÃ¡t frame 6 byte (2400 8N2) rá»“i nháº­n pháº£n há»“i xung tá»« slot Ä‘Æ°á»£c há»i.
// Giá»‘ng há»‡t max-wheels-phase1 (Ä‘Ã£ kiá»ƒm chá»©ng trÃªn motor tháº­t).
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
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(tx, -1));

    rmt_receive_config_t config{};
    config.signal_range_min_ns = 3000;  // tá»‘i Ä‘a ~3187 ns (255 tick @80 MHz)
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

struct Chain {
    maxbus::Commands cmd{probe, probe, probe, probe};
    std::array<int, 4> type{-1, -1, -1, -1};  // -1 = chÆ°a cÃ³ module / chÆ°a biáº¿t loáº¡i
};

// DÃ² cáº£ 4 vá»‹ trÃ­ theo vÃ²ng nhÆ° MeccaBrain (trace PDF 02: FE ... -> FC ... -> 00).
Chain discover() {
    puts("discovery begin");
    Chain chain;
    for (unsigned round = 0; round < discoveryRounds; ++round) {
        for (unsigned slot = 0; slot < 4; ++slot) {
            const uint8_t sent = chain.cmd[slot];
            const auto reply = exchange(chain.cmd, slot);
            if (reply.status != maxbus::Status::ok) continue;
            printf("discovery round=%u slot=%u cmd=%02X rx=%02X", round, slot, sent, reply.value);
            printLastPulses();
            putchar('\n');
            if (sent == probe && reply.value == probe) {
                chain.cmd[slot] = askType;
            } else if (sent == askType && reply.value >= 0x01 && reply.value <= 0x06) {
                chain.type[slot] = reply.value;
                chain.cmd[slot] = operate;
            }
        }
    }
    for (unsigned slot = 0; slot < 4; ++slot) {
        printf("module slot=%u type=%d name=%s\n", slot, chain.type[slot],
               chain.type[slot] < 0 ? "none" : typeName(chain.type[slot]));
    }
    return chain;
}

// QuÃ©t lá»‡nh: thá»­ má»i byte (trá»« FC/FE/FF cá»§a discovery/Ä‘áº§u frame) lÃªn slot IR, má»—i byte scanFrames láº§n,
// rá»“i kiá»ƒm tra DD cÃ²n tráº£ lá»i. Máº¥t tráº£ lá»i thÃ¬ dÃ² láº¡i. In má»™t dÃ²ng "scan cmd=XX ..." cho má»—i byte.
constexpr unsigned scanFrames = 10;
constexpr unsigned scanCheckFrames = 4;

bool irPresent(const Chain& chain, int& irSlot) {
    irSlot = -1;
    for (unsigned slot = 0; slot < 4; ++slot) {
        if (chain.type[slot] == typeIr) {
            irSlot = static_cast<int>(slot);
            return true;
        }
    }
    return false;
}

void scanCommands(Chain& chain, int& irSlot) {
    printf("scan begin frames=%u\n", scanFrames);
    unsigned lost = 0;
    for (unsigned b = 0x00; b <= 0xfd; ++b) {
        if (b == askType) continue;
        std::array<uint16_t, 256> seen{};
        unsigned errors = 0;
        maxbus::Commands frame = chain.cmd;
        frame[irSlot] = static_cast<uint8_t>(b);
        for (unsigned i = 0; i < scanFrames; ++i) {
            const auto reply = exchange(frame, static_cast<unsigned>(irSlot));
            if (reply.status == maxbus::Status::ok) {
                ++seen[reply.value];
            } else {
                ++errors;
            }
            vTaskDelay(1);
        }
        printf("scan cmd=%02X err=%u values=", b, errors);
        bool first = true;
        for (unsigned v = 0; v < seen.size(); ++v) {
            if (!seen[v]) continue;
            printf("%s%02X:%u", first ? "" : ",", v, seen[v]);
            first = false;
        }
        if (first) printf("-");
        // Kiá»ƒm tra cáº£m biáº¿n cÃ²n bÃ¬nh thÆ°á»ng báº±ng DD.
        frame[irSlot] = irRead;
        int check = -1;
        for (unsigned i = 0; i < scanCheckFrames; ++i) {
            const auto reply = exchange(frame, static_cast<unsigned>(irSlot));
            if (reply.status == maxbus::Status::ok) check = reply.value;
            vTaskDelay(1);
        }
        if (check < 0) {
            printf(" check=lost\n");
            ++lost;
            chain = discover();
            if (!irPresent(chain, irSlot)) {
                puts("scan abort: ir sensor gone (rÃºt cáº¯m nguá»“n 5 V rá»“i gá»­i d)");
                return;
            }
        } else {
            printf(" check=%02X\n", check);
        }
    }
    printf("scan done lost=%u\n", lost);
}

int readKeyBlocking() {
    for (int tries = 0; tries < 200; ++tries) {  // chá» tá»‘i Ä‘a ~2 s cho kÃ½ tá»± káº¿ tiáº¿p
        const int key = getchar();
        if (key != EOF) return key;
        clearerr(stdin);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return EOF;
}

int hexDigit(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// HÃ ng Ä‘á»£i phÃ­m: byte tháº¥p = kÃ½ tá»±; vá»›i x/c byte cao = byte lá»‡nh hex Ä‘i kÃ¨m (xHH, cHH).
void readKeys(void*) {
    while (true) {
        const int key = getchar();
        if (key == EOF) {
            clearerr(stdin);
        } else if (key == 'x' || key == 'c') {
            const int hi = hexDigit(readKeyBlocking());
            const int lo = hexDigit(readKeyBlocking());
            if (hi >= 0 && lo >= 0) {
                const uint16_t input = static_cast<uint16_t>(key | ((hi << 4 | lo) << 8));
                xQueueSend(keys, &input, 0);
            } else {
                printf("%c cáº§n 2 chá»¯ sá»‘ hex, vÃ­ dá»¥ %cE5\n", key, key);
            }
        } else if (key == 'd' || key == 'v' || key == 'm' || key == '1' || key == '2' || key == '3' ||
                   key == 'S' || key == 'r') {
            const uint16_t input = static_cast<uint16_t>(key);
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
    puts("MAX IR sensor test | d=rediscover v=verbose 1=forum(DF,DD) 2=pdf(DD) 3=mc(A0) m=next mode"
         " S=scan all command bytes xHH=send HH x10 cHH=read with HH r=rotate DD/D9/DA"
         " | motor chá»‰ nháº­n 00");

    bool verbose = true;  // máº·c Ä‘á»‹nh in má»i láº§n Ä‘á»c Ä‘á»ƒ tools/ir_capture.py cÃ³ Ä‘á»§ máº«u; phÃ­m v táº¯t bá»›t
    unsigned modeIndex = 0;
    uint8_t readOverride = 0;  // khÃ¡c 0: lá»‡nh Ä‘á»c liÃªn tá»¥c Ä‘áº·t báº±ng cHH
    // phÃ­m r: má»—i frame má»™t lá»‡nh, xoay vÃ²ng DD/D9/DA. KhÃ´ng dÃ¹ng E0..EF: Ä‘o Ä‘Æ°á»£c lÃ  chÃºng lÃ m module
    // tá»± reset (máº¥t ID) sau vÃ i giÃ¢y tá»›i vÃ i phÃºt; D9/DA cho cÃ¹ng sá»‘ analog mÃ  khÃ´ng reset.
    bool rotate = false;
    constexpr std::array<uint8_t, 3> rotateCmds{irRead, 0xd9, 0xda};
    for (;;) {
        Chain chain = discover();
        int irSlot = -1;
        for (unsigned slot = 0; slot < 4; ++slot) {
            if (chain.type[slot] == typeIr) {
                irSlot = static_cast<int>(slot);
                break;
            }
        }
        printf("ready=%d ir_slot=%d mode=%s\n", irSlot >= 0, irSlot, modes[modeIndex].name);

        unsigned frames = 0;
        int lastValue = -1;
        int64_t lastPrint = 0;
        unsigned okCount = 0;
        unsigned errCount = 0;
        bool rediscover = false;
        while (!rediscover) {
            uint16_t input = 0;
            if (xQueueReceive(keys, &input, 0) == pdTRUE) {
                const char key = static_cast<char>(input & 0xff);
                const uint8_t arg = static_cast<uint8_t>(input >> 8);
                if (key == 'x' && irSlot >= 0) {
                    maxbus::Commands once = chain.cmd;
                    once[irSlot] = arg;
                    printf("send cmd=%02X x%u rx=", arg, scanFrames);
                    for (unsigned i = 0; i < scanFrames; ++i) {
                        const auto reply = exchange(once, static_cast<unsigned>(irSlot));
                        if (reply.status == maxbus::Status::ok) {
                            printf("%02X ", reply.value);
                        } else {
                            printf("-- ");
                        }
                        vTaskDelay(1);
                    }
                    putchar('\n');
                    frames = irInitFrames;  // khÃ´ng gá»­i láº¡i DF, Ä‘á»ƒ xem byte vá»«a gá»­i cÃ³ giá»¯ tÃ¡c dá»¥ng khÃ´ng
                    lastValue = -1;
                }
                if (key == 'c') {
                    readOverride = arg;
                    frames = irInitFrames;
                    lastValue = -1;
                    printf("read cmd=%02X (c00 = vá» lá»‡nh cá»§a cháº¿ Ä‘á»™)\n", arg);
                }
                if (key == 'r') {
                    rotate = !rotate;
                    printf("rotate=%d cmds=DD,D9,DA\n", rotate);
                }
                if (key == 'd') rediscover = true;
                if (key == 'v') {
                    verbose = !verbose;
                    printf("verbose=%d\n", verbose);
                }
                if (key == 'S' && irSlot >= 0) {
                    scanCommands(chain, irSlot);
                    if (irSlot < 0) continue;
                    frames = 0;  // gá»­i láº¡i DF sau khi quÃ©t
                    lastValue = -1;
                }
                if (key == 'm' || (key >= '1' && key <= '3')) {
                    modeIndex = key == 'm' ? (modeIndex + 1) % modes.size() : static_cast<unsigned>(key - '1');
                    frames = 0;  // cháº¿ Ä‘á»™ forum gá»­i láº¡i DF
                    lastValue = -1;
                    okCount = errCount = 0;
                    printf("mode=%s init=%s read=%02X\n", modes[modeIndex].name,
                           modes[modeIndex].init ? "DF" : "none", modes[modeIndex].read);
                }
            }
            if (irSlot < 0) {  // khÃ´ng cÃ³ IR: chá»‰ giá»¯ motor á»Ÿ 00 vÃ  chá» lá»‡nh d
                exchange(chain.cmd, 0);
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            const ReadMode& mode = modes[modeIndex];
            maxbus::Commands frame = chain.cmd;  // motor + module khÃ¡c: 00; slot trá»‘ng: FE
            const bool initFrame = mode.init && frames < irInitFrames;
            frame[irSlot] = initFrame ? irInit : (readOverride ? readOverride : mode.read);
            if (!initFrame && rotate) frame[irSlot] = rotateCmds[frames % rotateCmds.size()];
            const auto reply = exchange(frame, static_cast<unsigned>(irSlot));
            ++frames;
            const int64_t now = esp_timer_get_time();
            if (reply.status != maxbus::Status::ok) {
                ++errCount;
                printf("ir slot=%d mode=%s cmd=%02X status=%s", irSlot, mode.name, frame[irSlot],
                       statusName(reply.status));
                printLastPulses();
                printTx();
                putchar('\n');
                continue;
            }
            ++okCount;
            const unsigned left = reply.value >> 4;
            const unsigned right = reply.value & 0x0f;
            const bool changed = reply.value != lastValue;
            if (initFrame || verbose || changed || now - lastPrint >= heartbeatUs) {
                printf("ir t_ms=%lld slot=%d mode=%s cmd=%02X rx=%02X value=%u left=%u right=%u",
                       static_cast<long long>(now / 1000), irSlot, mode.name, frame[irSlot], reply.value,
                       reply.value, left, right);
                if (mode.nibbles) {
                    printf(" left_mm~%u right_mm~%u", left * mmPerStepX10 / 10, right * mmPerStepX10 / 10);
                } else {
                    printf(" mc_mm~%d", static_cast<int>(962.0f - 6.75f * reply.value));
                }
                printf(" ok=%u err=%u", okCount, errCount);
                printTx();
                putchar('\n');
                lastPrint = now;
            }
            if (!initFrame) lastValue = reply.value;
            vTaskDelay(1);
        }
    }
}
