#include "AppBridge.hpp"
#include "StreamConverters.hpp"
#include "UdpCommandRouter.hpp"
#include "bsp_can.h"
#ifdef C5_DIAGNOSTICS
#include "Bench.hpp"
#endif

#include "AppConfig.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern "C" {
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp/interface/bsp_uart.h"
#include "driver/uart.h"
}

namespace wireless_serial {

namespace {

constexpr std::size_t kStm32UartFrameSize = 9U;
constexpr std::size_t kCanRxUdpLineCapacity = 1024U;
constexpr std::uint8_t kStm32FrameHeader0 = 0xAAU;
constexpr std::uint8_t kStm32FrameHeader1 = 0x55U;

struct Stm32UartParser {
    std::array<std::uint8_t, kStm32UartFrameSize> frame{};
    std::size_t used = 0U;
};

struct A55aForwarder {
    std::array<std::uint8_t, 512> pending{};
    std::size_t used = 0U;
};

struct TextLineParser {
    std::array<char, 192> line{};
    std::size_t used = 0U;
};

std::atomic<std::uint32_t> g_uartFrameCount{0};
std::atomic<std::uint32_t> g_uartFrameOverflows{0};

// Each UART task owns one slot for its lifetime. Keep the streaming buffers
// off the 4096-byte task stack, including during nested converter callbacks.
struct UartParsers {
    Stm32UartParser stm32{};
    A55aForwarder a55a{};
    TextLineParser text{};
    TextToA55aConverter textA55a{};
    FixedBinaryToA55aConverter fixedA55a{};
    UartFrameParser frames{};
};

FixedBinaryTemplate fixedTemplate(const AppSettings &settings)
{
    FixedBinaryTemplate tpl{};
    tpl.frameLen = settings.fixedFrameLen;
    tpl.sampleType = static_cast<FixedSampleType>(settings.fixedSampleType);
    tpl.channels = settings.fixedChannels;
    tpl.bigEndian = settings.fixedBigEndian;
    tpl.syncLen = settings.fixedSyncLen;
    std::copy_n(settings.fixedSyncBytes, tpl.syncBytes.size(), tpl.syncBytes.begin());
    tpl.tailLen = settings.fixedTailLen;
    std::copy_n(settings.fixedTailBytes, tpl.tailBytes.size(), tpl.tailBytes.begin());
    return tpl;
}

bool sameTemplate(const FixedBinaryTemplate &a, const FixedBinaryTemplate &b)
{
    return a.frameLen == b.frameLen && a.sampleType == b.sampleType && a.channels == b.channels &&
           a.bigEndian == b.bigEndian && a.syncLen == b.syncLen && a.syncBytes == b.syncBytes &&
           a.tailLen == b.tailLen && a.tailBytes == b.tailBytes;
}

void updateUartPreview(AppState &state, const std::uint8_t *data, std::size_t length)
{
    if ((data == nullptr) || (length == 0U)) {
        return;
    }

    bool printable = true;
    for (std::size_t i = 0U; i < length && i < 28U; ++i) {
        const std::uint8_t byte = data[i];
        if (byte == '\r' || byte == '\n' || byte == '\t') {
            continue;
        }
        if (byte < 0x20U || byte > 0x7EU) {
            printable = false;
            break;
        }
    }

    if (printable) {
        char text[48]{};
        std::size_t used = 0U;
        for (std::size_t i = 0U; i < length && used + 1U < sizeof(text); ++i) {
            char ch = static_cast<char>(data[i]);
            if (ch == '\r' || ch == '\n') {
                ch = ' ';
            }
            if (ch == '\t') {
                ch = ' ';
            }
            if (ch >= 0x20 && ch <= 0x7E) {
                text[used++] = ch;
            }
        }
        text[used] = '\0';
        std::snprintf(state.uartPreview, sizeof(state.uartPreview), "%.46s", used > 0U ? text : "-");
        return;
    }

    char hex[56]{};
    std::size_t used = 0U;
    const std::size_t show = std::min<std::size_t>(length, 10U);
    for (std::size_t i = 0U; i < show && used + 4U < sizeof(hex); ++i) {
        const int written = std::snprintf(hex + used, sizeof(hex) - used, "%02X%s",
                                          static_cast<unsigned>(data[i]),
                                          (i + 1U < show) ? " " : "");
        if (written <= 0) {
            break;
        }
        used += static_cast<std::size_t>(written);
    }
    std::snprintf(state.uartPreview, sizeof(state.uartPreview), "HEX %s", hex);
}

void updateUartHardwareErrors(AppState &state)
{
    bsp_uart_error_counters_t uart1{};
    bsp_uart_error_counters_t uart2{};
    (void)bsp_uart_get_error_counters(BSP_UART_APP, &uart1);
    (void)bsp_uart_get_error_counters(BSP_UART_APP2, &uart2);
    state.uartHwFrameErrors = uart1.frame_errors + uart2.frame_errors;
    state.uartHwParityErrors = uart1.parity_errors + uart2.parity_errors;
    state.uartHwFifoOverflows = uart1.fifo_overflows + uart2.fifo_overflows;
    state.uartHwBufferFull = uart1.buffer_full + uart2.buffer_full;
}

std::uint16_t readLe16(const std::uint8_t *data)
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      (static_cast<std::uint16_t>(data[1]) << 8U));
}

std::uint8_t checksumXor(const std::uint8_t *data, std::size_t length)
{
    std::uint8_t checksum = 0U;
    for (std::size_t i = 0U; i < length; ++i) {
        checksum ^= data[i];
    }
    return checksum;
}

void sendA55aFrame(std::uint16_t phaseA, std::uint16_t phaseB, std::uint16_t phaseC)
{
    const float values[3] = {
        static_cast<float>(phaseA),
        static_cast<float>(phaseB),
        static_cast<float>(phaseC),
    };
    std::array<std::uint8_t, sizeof(values) + 7U> packet{};
    std::size_t outLen = 0U;
    appendA55aFrame(values, 3U, packet.data(), outLen);
    udpSendBytes(ByteView(packet.data(), outLen));

    withAppState([&](AppState &state) {
        state.uartRxBytes += static_cast<std::uint32_t>(kStm32UartFrameSize);
        state.uartRxPackets += 1U;
        state.uartStm32Frames += 1U;
        state.uartStm32PhaseA = phaseA;
        state.uartStm32PhaseB = phaseB;
        state.uartStm32PhaseC = phaseC;
        state.uartStm32LastValid = true;
        state.lastUartTick = xTaskGetTickCount();
        std::snprintf(state.lastUart, sizeof(state.lastUart), "A%u B%u C%u",
                      static_cast<unsigned>(phaseA),
                      static_cast<unsigned>(phaseB),
                      static_cast<unsigned>(phaseC));
    });
}

void compactPending(A55aForwarder &forwarder, std::size_t consumed)
{
    if (consumed >= forwarder.used) {
        forwarder.used = 0U;
        return;
    }
    const std::size_t remaining = forwarder.used - consumed;
    std::memmove(forwarder.pending.data(), forwarder.pending.data() + consumed, remaining);
    forwarder.used = remaining;
}

bool sendA55aBytes(A55aForwarder &forwarder, const std::uint8_t *data, std::size_t length)
{
    if ((data == nullptr) || (length == 0U)) {
        return false;
    }

    bool emitted = false;
    std::size_t offset = 0U;
    while (offset < length) {
        const std::size_t available = forwarder.pending.size() - forwarder.used;
        if (available == 0U) {
            forwarder.used = 0U;
        }
        const std::size_t copy = std::min<std::size_t>(forwarder.pending.size() - forwarder.used, length - offset);
        std::memcpy(forwarder.pending.data() + forwarder.used, data + offset, copy);
        forwarder.used += copy;
        offset += copy;

        while (forwarder.used >= 2U) {
            std::size_t hdr = 0U;
            while (hdr + 1U < forwarder.used && !(forwarder.pending[hdr] == 0xA5U && forwarder.pending[hdr + 1U] == 0x5AU)) {
                ++hdr;
            }
            if (hdr > 0U) {
                compactPending(forwarder, hdr);
            }
            if (forwarder.used < 6U) {
                break;
            }
            const std::uint8_t count = forwarder.pending[2];
            const std::size_t payloadLen = static_cast<std::size_t>(forwarder.pending[4]) |
                                           (static_cast<std::size_t>(forwarder.pending[5]) << 8U);
            if (count == 0U || count > 32U || payloadLen != static_cast<std::size_t>(count) * 4U) {
                compactPending(forwarder, 1U);
                continue;
            }
            const std::size_t frameLength = 6U + payloadLen + 1U;
            if (forwarder.used < frameLength) {
                break;
            }
            std::uint8_t sum = 0U;
            for (std::size_t i = 2U; i < 6U + payloadLen; ++i) {
                sum = static_cast<std::uint8_t>(sum + forwarder.pending[i]);
            }
            if (sum != forwarder.pending[6U + payloadLen]) {
                compactPending(forwarder, 1U);
                continue;
            }
            udpSendBytes(ByteView(forwarder.pending.data(), frameLength));
            emitted = true;
            withAppState([&](AppState &state) {
                state.uartRxBytes += static_cast<std::uint32_t>(frameLength);
                state.uartRxPackets += 1U;
                state.uartA55aFrames += 1U;
                state.lastUartTick = xTaskGetTickCount();
                std::snprintf(state.lastUart, sizeof(state.lastUart), "A55A %luB", static_cast<unsigned long>(frameLength));
            });
            compactPending(forwarder, frameLength);
        }
    }
    return emitted;
}

bool consumeStm32UartBytes(Stm32UartParser &parser, const std::uint8_t *data, std::size_t length)
{
    if (data == nullptr) {
        return false;
    }

    bool emitted = false;
    std::uint32_t syncDrops = 0U;
    for (std::size_t i = 0U; i < length; ++i) {
        const std::uint8_t byte = data[i];
        if (parser.used == 0U && byte != kStm32FrameHeader0) {
            syncDrops += 1U;
            continue;
        }
        if (parser.used == 1U && byte != kStm32FrameHeader1) {
            parser.used = (byte == kStm32FrameHeader0) ? 1U : 0U;
            parser.frame[0] = kStm32FrameHeader0;
            syncDrops += 1U;
            continue;
        }

        parser.frame[parser.used] = byte;
        parser.used += 1U;
        if (parser.used == parser.frame.size()) {
            const std::uint8_t expectedChecksum = checksumXor(&parser.frame[2], 6U);
            if (parser.frame[8] == expectedChecksum) {
                const std::uint16_t phaseA = readLe16(&parser.frame[2]);
                const std::uint16_t phaseB = readLe16(&parser.frame[4]);
                const std::uint16_t phaseC = readLe16(&parser.frame[6]);
                sendA55aFrame(phaseA, phaseB, phaseC);
                emitted = true;
            } else {
                withAppState([](AppState &state) {
                    state.uartParseErrors += 1U;
                    state.lastUartTick = xTaskGetTickCount();
                    std::snprintf(state.lastUart, sizeof(state.lastUart), "STM32 CRC ERR");
                });
            }
            parser.used = 0U;
        }
    }
    if (syncDrops > 0U) {
        withAppState([&](AppState &state) {
            state.uartSyncDrops += syncDrops;
            if (state.lastUart[0] == '-' || state.lastUart[0] == '\0') {
                state.lastUartTick = xTaskGetTickCount();
                std::snprintf(state.lastUart, sizeof(state.lastUart), "STM32 SYNC DROP %lu",
                              static_cast<unsigned long>(syncDrops));
            }
        });
    }
    return emitted;
}

void sendRawBytes(const std::uint8_t *data, std::size_t length)
{
    queueRawBytes(ByteView(data, length));
    withAppState([&](AppState &state) {
        state.uartRxBytes += static_cast<std::uint32_t>(length);
        state.uartRxPackets += 1U;
        state.uartRawPackets += 1U;
        state.lastUartTick = xTaskGetTickCount();
        std::snprintf(state.lastUart, sizeof(state.lastUart), "RAW %luB", static_cast<unsigned long>(length));
    });
}

bool textStartsWith(const char *text, const char *prefix)
{
    return text != nullptr && prefix != nullptr && std::strncmp(text, prefix, std::strlen(prefix)) == 0;
}

const char *findNextTextKey(const char *field)
{
    if (field == nullptr) {
        return nullptr;
    }
    for (const char *cursor = field; *cursor != '\0'; ++cursor) {
        if (!((*cursor >= 'A' && *cursor <= 'Z') || (*cursor >= 'a' && *cursor <= 'z') || *cursor == '_')) {
            continue;
        }
        const char *key = cursor;
        cursor += 1;
        while ((*cursor >= 'A' && *cursor <= 'Z') || (*cursor >= 'a' && *cursor <= 'z') ||
               (*cursor >= '0' && *cursor <= '9') || *cursor == '_') {
            cursor += 1;
        }
        if (*cursor == '=') {
            return key;
        }
        cursor = key;
    }
    return nullptr;
}

bool copyTextField(const char *line, const char *key, char *out, std::size_t outSize)
{
    if (line == nullptr || key == nullptr || out == nullptr || outSize == 0U) {
        return false;
    }
    const char *field = std::strstr(line, key);
    if (field == nullptr) {
        return false;
    }
    field += std::strlen(key);
    const char *nextKey = findNextTextKey(field);
    const char *end = nextKey != nullptr ? nextKey : (field + std::strlen(field));
    while (end > field && (end[-1] == ',' || end[-1] == ';' || end[-1] == ' ' || end[-1] == '\t')) {
        end -= 1;
    }
    std::size_t used = 0U;
    while ((field + used) < end && used + 1U < outSize) {
        out[used] = field[used];
        used += 1U;
    }
    out[used] = '\0';
    return used > 0U;
}

bool parseTextUintField(const char *line, const char *key, std::uint32_t &out)
{
    char value[24]{};
    if (!copyTextField(line, key, value, sizeof(value))) {
        return false;
    }
    char *end = nullptr;
    const unsigned long parsed = std::strtoul(value, &end, 0);
    if (end == value || *end != '\0') {
        return false;
    }
    out = static_cast<std::uint32_t>(parsed);
    return true;
}

void parseG431CanStatusLine(const char *line, AppState &state)
{
    std::uint32_t value = 0U;
    state.uartG431CanStatusValid = true;
    if (parseTextUintField(line, "RX=", value)) {
        state.uartG431CanRxFrames = value;
    }
    if (parseTextUintField(line, "TX=", value)) {
        state.uartG431CanTxFrames = value;
    }
    if (parseTextUintField(line, "ERR=", value)) {
        state.uartG431CanErrors = value;
    }
    if (parseTextUintField(line, "RXB=", value)) {
        state.uartG431CanRxBytes = value;
    }
    if (parseTextUintField(line, "TXB=", value)) {
        state.uartG431CanTxBytes = value;
    }
    if (parseTextUintField(line, "RXF=", value)) {
        state.uartG431CanRxFdFrames = value;
    }
    if (parseTextUintField(line, "TXF=", value)) {
        state.uartG431CanTxFdFrames = value;
    }
    if (parseTextUintField(line, "LID=", value)) {
        state.uartG431CanLastId = value;
    }
    if (parseTextUintField(line, "LDLC=", value)) {
        state.uartG431CanLastDlc = static_cast<std::uint8_t>(std::min<std::uint32_t>(value, 15U));
    }
    if (parseTextUintField(line, "LEN=", value)) {
        state.uartG431CanLastLen = static_cast<std::uint8_t>(std::min<std::uint32_t>(value, 64U));
    }
    if (parseTextUintField(line, "FSTART=", value)) {
        state.uartG431CanFilterStart = value;
    }
    if (parseTextUintField(line, "FEND=", value)) {
        state.uartG431CanFilterEnd = value;
    }
    if (parseTextUintField(line, "FEXT=", value)) {
        state.uartG431CanFilterExt = value != 0U;
    }
    if (parseTextUintField(line, "HWF=", value)) {
        state.uartG431CanHwFilter = value != 0U;
    }
    if (parseTextUintField(line, "FDROP=", value)) {
        state.uartG431CanFilterDrops = value;
    }
    if (parseTextUintField(line, "FLID=", value)) {
        state.uartG431CanFilterLastId = value;
    }
    if (parseTextUintField(line, "FLEN=", value)) {
        state.uartG431CanFilterLastLen = static_cast<std::uint8_t>(std::min<std::uint32_t>(value, 64U));
    }
    if (parseTextUintField(line, "TXQ=", value)) {
        state.uartG431CanTxQueue = value;
    }
    if (parseTextUintField(line, "TXQD=", value)) {
        state.uartG431CanTxQueueDrops = value;
    }
    copyTextField(line, "BUS=", state.uartG431CanBus, sizeof(state.uartG431CanBus));
    copyTextField(line, "FILTER=", state.uartG431CanFilter, sizeof(state.uartG431CanFilter));
    copyTextField(line, "LFLAGS=", state.uartG431CanLastFlags, sizeof(state.uartG431CanLastFlags));
    copyTextField(line, "LDATA=", state.uartG431CanLastData, sizeof(state.uartG431CanLastData));
}

void parseG431CanFrameLine(const char *line, bool tx, AppState &state)
{
    std::uint32_t value = 0U;
    state.uartG431CanStatusValid = true;
    if (tx) {
        state.uartG431CanTxFrames += 1U;
    } else {
        state.uartG431CanRxFrames += 1U;
    }
    if (parseTextUintField(line, "ID=", value)) {
        state.uartG431CanLastId = value;
    }
    if (parseTextUintField(line, "DLC=", value)) {
        state.uartG431CanLastDlc = static_cast<std::uint8_t>(std::min<std::uint32_t>(value, 15U));
    }
    if (parseTextUintField(line, "LEN=", value)) {
        state.uartG431CanLastLen = static_cast<std::uint8_t>(std::min<std::uint32_t>(value, 64U));
        if (tx) {
            state.uartG431CanTxBytes += value;
        } else {
            state.uartG431CanRxBytes += value;
        }
    }
    bool ext = false;
    bool fd = false;
    bool brs = false;
    bool rtr = false;
    if (parseTextUintField(line, "EXT=", value)) {
        ext = value != 0U;
    }
    if (parseTextUintField(line, "FD=", value)) {
        fd = value != 0U;
        if (fd) {
            if (tx) {
                state.uartG431CanTxFdFrames += 1U;
            } else {
                state.uartG431CanRxFdFrames += 1U;
            }
        }
    }
    if (parseTextUintField(line, "BRS=", value)) {
        brs = value != 0U;
    }
    if (parseTextUintField(line, "RTR=", value)) {
        rtr = value != 0U;
    }
    copyTextField(line, "DATA=", state.uartG431CanLastData, sizeof(state.uartG431CanLastData));
    std::snprintf(state.uartG431CanBus, sizeof(state.uartG431CanBus), "FRAME");
    std::snprintf(state.uartG431CanLastFlags,
                  sizeof(state.uartG431CanLastFlags),
                  "%c%c%c",
                  ext ? 'E' : 'S',
                  rtr ? 'R' : (fd ? 'F' : '-'),
                  brs ? 'B' : '-');
}

void noteTextUartLine(const char *line)
{
    if (line == nullptr || line[0] == '\0') {
        return;
    }

    char type[16] = "TEXT";
    bool g431Status = false;
    bool g431Can = false;
    if (textStartsWith(line, "INFO:")) {
        std::snprintf(type, sizeof(type), "INFO");
    } else if (textStartsWith(line, "STATUS:")) {
        std::snprintf(type, sizeof(type), "STATUS");
        g431Status = true;
    } else if (textStartsWith(line, "CAN_STATUS:")) {
        std::snprintf(type, sizeof(type), "CAN_STAT");
        g431Can = true;
    } else if (textStartsWith(line, "FDCAN_RX:") || textStartsWith(line, "CAN_RX:")) {
        std::snprintf(type, sizeof(type), "CAN_RX");
        g431Can = true;
    } else if (textStartsWith(line, "FDCAN_TX:") || textStartsWith(line, "CAN_TX:")) {
        std::snprintf(type, sizeof(type), "CAN_TX");
        g431Can = true;
    } else if (textStartsWith(line, "ZERO_STATUS:")) {
        std::snprintf(type, sizeof(type), "ZERO");
        g431Status = true;
    } else if (textStartsWith(line, "OK:")) {
        std::snprintf(type, sizeof(type), "OK");
    } else if (textStartsWith(line, "ERROR:")) {
        std::snprintf(type, sizeof(type), "ERROR");
    } else {
        return;
    }

    withAppState([&](AppState &state) {
        state.uartTextFrames += 1U;
        if (g431Status) {
            state.uartG431StatusFrames += 1U;
        }
        if (g431Can) {
            state.uartG431CanFrames += 1U;
        }
        if (textStartsWith(line, "CAN_STATUS:")) {
            parseG431CanStatusLine(line, state);
        } else if (textStartsWith(line, "FDCAN_RX:") || textStartsWith(line, "CAN_RX:")) {
            parseG431CanFrameLine(line, false, state);
        } else if (textStartsWith(line, "FDCAN_TX:") || textStartsWith(line, "CAN_TX:")) {
            parseG431CanFrameLine(line, true, state);
        }
        state.lastUartTick = xTaskGetTickCount();
        std::snprintf(state.lastUartTextType, sizeof(state.lastUartTextType), "%s", type);
        std::snprintf(state.lastUartText, sizeof(state.lastUartText), "%.63s", line);
        std::snprintf(state.lastUart, sizeof(state.lastUart), "%s %.46s", type, line);
    });
}

void consumeTextUartBytes(TextLineParser &parser, const std::uint8_t *data, std::size_t length)
{
    if (data == nullptr) {
        return;
    }
    for (std::size_t i = 0U; i < length; ++i) {
        const char ch = static_cast<char>(data[i]);
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            parser.line[std::min<std::size_t>(parser.used, parser.line.size() - 1U)] = '\0';
            noteTextUartLine(parser.line.data());
            parser.used = 0U;
            continue;
        }
        if (parser.used + 1U >= parser.line.size()) {
            parser.used = 0U;
            withAppState([](AppState &state) {
                state.uartParseErrors += 1U;
                state.lastUartTick = xTaskGetTickCount();
                std::snprintf(state.lastUart, sizeof(state.lastUart), "TEXT LINE OVERFLOW");
            });
            continue;
        }
        if ((ch >= 0x20 && ch <= 0x7E) || ch == '\t') {
            parser.line[parser.used++] = ch;
        }
    }
}

int hexValue(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return ch - 'a' + 10;
    }
    if (ch >= 'A' && ch <= 'F') {
        return ch - 'A' + 10;
    }
    return -1;
}

} // namespace

void formatCanFrameFlags(const CanFrame &frame, char (&flags)[4])
{
    flags[0] = frame.extendedId ? 'E' : 'S';
    flags[1] = frame.remoteFrame ? 'R' : (frame.fdFrame ? 'F' : '-');
    flags[2] = frame.bitrateSwitch ? 'B' : '-';
    flags[3] = '\0';
}

void updateLastCanFrame(AppState &state, const CanFrame &frame, bool tx)
{
    const std::uint8_t payloadBytes = std::min<std::uint8_t>(frame.dlc, static_cast<std::uint8_t>(frame.data.size()));
    state.canLastValid = true;
    state.canLastTx = tx;
    state.canLastId = frame.id;
    state.canLastDlc = frame.dlc;
    state.canLastPayloadBytes = payloadBytes;
    state.canLastExtended = frame.extendedId;
    state.canLastRemote = frame.remoteFrame;
    state.canLastFd = frame.fdFrame;
    state.canLastBrs = frame.bitrateSwitch;
    std::fill(state.canLastData.begin(), state.canLastData.end(), 0U);
    std::copy_n(frame.data.begin(), payloadBytes, state.canLastData.begin());
}

bool initUartBridge()
{
    const auto baudrate = copyAppState().settings.uartBaud;
    return reinitUartBridge(baudrate);
}

bool reinitUartBridge(std::uint32_t baudrate)
{
    flushRawQueue();
    const auto uart1Status = g_mcuUart1.init(baudrate);
    const auto uart2Status = kEnableSecondUartBridge ? g_mcuUart2.init(baudrate) : Status::Error;
    // Leave room in the hardware FIFO for bursts while Wi-Fi interrupts run.
    const bool uart1Ok = uart1Status == Status::Ok && uart_set_rx_full_threshold(UART_NUM_1, 64) == ESP_OK;
    const bool uart2Ok = uart2Status == Status::Ok && uart_set_rx_full_threshold(UART_NUM_0, 64) == ESP_OK;
    if (!uart1Ok) {
        ESP_LOGW(kTag, "UART1 bridge init failed");
    }
    if (kEnableSecondUartBridge && !uart2Ok) {
        ESP_LOGW(kTag, "UART0 bridge init failed");
    }
    const bool ok = uart1Ok || uart2Ok;
    withAppState([&](AppState &state) {
        state.uartLastInitStatus = static_cast<std::int32_t>(ok ? Status::Ok : uart1Status);
        if (ok) {
            state.settings.uartBaud = baudrate;
            requestSaveAppSettings();
        }
    });
    if (ok) {
        ESP_LOGI(kTag,
                 "UART bridge baud=%lu channel=%s",
                 static_cast<unsigned long>(baudrate),
                 uartChannelName(copyAppState().settings.uartChannel));
    }
    return ok;
}

bool uartChannelEnabled(UartBridgeChannel setting, std::uint8_t channel)
{
    if (setting == UartBridgeChannel::Both) {
        return true;
    }
    if (channel == 1U) {
        return setting == UartBridgeChannel::Uart1;
    }
    if (channel == 2U) {
        return setting == UartBridgeChannel::Uart0;
    }
    return false;
}

bool initCanBridge()
{
    const auto settings = copyAppState().settings;
    const std::uint32_t features = g_can.features();
    const bool enableCanFd = settings.canFdEnabled && ((features & BSP_CAN_FEATURE_CAN_FD) != 0U);
    const bool enableBrs = enableCanFd && settings.canBitrateSwitch && ((features & BSP_CAN_FEATURE_BITRATE_SWITCH) != 0U);
    bsp_can_config_t config{};
    auto status = g_can.defaultConfig(config, enableCanFd);
    if (status == Status::Ok) {
        config.nominal_bitrate = settings.canNominalBitrate;
        config.data_bitrate = enableCanFd ? settings.canDataBitrate : 0U;
        config.enable_can_fd = enableCanFd;
        config.bitrate_switch = enableBrs;
        config.listen_only = settings.canListenOnly;
        config.tx_queue_len = 32U;
        config.rx_queue_len = 32U;
        config.filter_enabled = settings.canFilterEnabled;
        config.filter_ext = settings.canFilterExt;
        config.filter_start = settings.canFilterStart;
        config.filter_end = settings.canFilterEnd;
        if (g_canLock != nullptr) {
            xSemaphoreTake(g_canLock, portMAX_DELAY);
        }
        status = g_can.init(config);
        if (g_canLock != nullptr) {
            xSemaphoreGive(g_canLock);
        }
    }
    if (status == Status::Ok || status == Status::Busy) {
        withAppState([&](AppState &state) {
            state.canStarted = true;
            state.canFeatures = features;
            state.canLastInitStatus = static_cast<std::int32_t>(status);
            state.settings.canFdEnabled = enableCanFd;
            state.settings.canBitrateSwitch = enableBrs;
        });
        ESP_LOGI(kTag, "CAN bridge init: fd=%d brs=%d nominal=%lu data=%lu flt=%d ext=%d range=0x%lX..0x%lX tx=GPIO9 rx=GPIO10",
                 enableCanFd ? 1 : 0,
                 enableBrs ? 1 : 0,
                 static_cast<unsigned long>(settings.canNominalBitrate),
                 static_cast<unsigned long>(enableCanFd ? settings.canDataBitrate : 0U),
                 settings.canFilterEnabled ? 1 : 0,
                 settings.canFilterExt ? 1 : 0,
                 static_cast<unsigned long>(settings.canFilterStart),
                 static_cast<unsigned long>(settings.canFilterEnd));
        return true;
    }
    ESP_LOGW(kTag, "CAN init failed status=%d", static_cast<int>(status));
    withAppState([&](AppState &state) {
        state.canStarted = false;
        state.canFeatures = features;
        state.canLastInitStatus = static_cast<std::int32_t>(status);
        std::snprintf(state.lastCan, sizeof(state.lastCan), "CAN UNSUPPORTED");
    });
    return false;
}

bool reinitCanBridge()
{
    if (g_canLock != nullptr) {
        xSemaphoreTake(g_canLock, portMAX_DELAY);
    }
    static_cast<void>(g_can.deinit());
    if (g_canLock != nullptr) {
        xSemaphoreGive(g_canLock);
    }
    return initCanBridge();
}

bool parseCanCommand(const char *text, CanFrame *out)
{
    if (text == nullptr || out == nullptr) {
        return false;
    }
    const auto settings = copyAppState().settings;
    wireless_serial::CanCommandFrame parsed{};
    if (!wireless_serial::parseCanCommandBytes(reinterpret_cast<const std::uint8_t *>(text),
                                               std::strlen(text),
                                               settings.canFdEnabled,
                                               settings.canBitrateSwitch,
                                               &parsed)) {
        return false;
    }
    CanFrame msg{};
    msg.id = parsed.id;
    msg.dlc = parsed.dlc;
    msg.data = parsed.data;
    msg.extendedId = parsed.extendedId;
    msg.fdFrame = parsed.fdFrame;
    msg.bitrateSwitch = parsed.bitrateSwitch;
    msg.remoteFrame = parsed.remoteFrame;
    *out = msg;
    return true;
}

bool sendUartCommand(const std::uint8_t *data, std::size_t length, Status *writeStatus)
{
    if (data == nullptr || length == 0U) {
        if (writeStatus != nullptr) {
            *writeStatus = Status::Param;
        }
        return false;
    }
    const auto channel = copyAppState().settings.uartChannel;
    const auto writeStatus1 =
        uartChannelEnabled(channel, 1U) ? g_mcuUart1.write(ByteView(data, length)) : Status::Error;
    const auto writeStatus2 =
        (kEnableSecondUartBridge && uartChannelEnabled(channel, 2U)) ? g_mcuUart2.write(ByteView(data, length)) : Status::Error;
    const bool ok = (writeStatus1 == Status::Ok) || (writeStatus2 == Status::Ok);
    const Status resultStatus = ok ? Status::Ok : writeStatus1;
    if (writeStatus != nullptr) {
        *writeStatus = resultStatus;
    }
    withAppState([&](AppState &state) {
        state.uartLastWriteStatus = static_cast<std::int32_t>(resultStatus);
        if (ok) {
            state.uartTxBytes += static_cast<std::uint32_t>(length);
            state.uartTxPackets += 1U;
        } else {
            state.uartWriteErrors += 1U;
        }
        state.lastUartTick = xTaskGetTickCount();
        std::snprintf(state.lastUart, sizeof(state.lastUart), "TX %luB %s",
                      static_cast<unsigned long>(length),
                      ok ? "OK" : "ERR");
    });
    return ok;
}

bool sendCanCommand(const CanFrame &can, Status *writeStatus)
{
    if (copyAppState().settings.canListenOnly) {
        if (writeStatus != nullptr) {
            *writeStatus = Status::Error;
        }
        withAppState([](AppState &state) {
            state.canLastWriteStatus = static_cast<std::int32_t>(Status::Error);
            state.canTxErrors += 1U;
            std::snprintf(state.lastCan, sizeof(state.lastCan), "TX BLOCKED LISTEN");
        });
        return false;
    }
    Status canStatus = Status::Error;
    if (g_canLock != nullptr) {
        xSemaphoreTake(g_canLock, portMAX_DELAY);
    }
    bsp_can_stats_t hwStats{};
    const bool hasStats = (bsp_can_get_stats(BSP_CAN_MAIN, &hwStats) == BSP_OK);
    if (hasStats && hwStats.bus_state == BSP_CAN_BUS_OFF) {
        static TickType_t s_lastRecoverTick = 0;
        const TickType_t now = xTaskGetTickCount();
        if (now - s_lastRecoverTick >= pdMS_TO_TICKS(500)) {
            s_lastRecoverTick = now;
            static_cast<void>(bsp_can_recover(BSP_CAN_MAIN));
        }
    }
    canStatus = g_can.write(can, 20U);
    if (bsp_can_get_stats(BSP_CAN_MAIN, &hwStats) == BSP_OK) {
        // refreshed after write
    }
    if (g_canLock != nullptr) {
        xSemaphoreGive(g_canLock);
    }
    if (writeStatus != nullptr) {
        *writeStatus = canStatus;
    }
    const bool ok = canStatus == Status::Ok;
    char flags[4]{};
    formatCanFrameFlags(can, flags);
    withAppState([&](AppState &state) {
        state.canLastWriteStatus = static_cast<std::int32_t>(canStatus);
        if (hasStats) {
            state.canTxEnqueued = hwStats.tx_enqueued;
            state.canTxHwDone = hwStats.tx_hw_done;
            state.canTxHwErrors = hwStats.tx_hw_errors;
            state.canBusErrors = hwStats.bus_errors;
            state.canRxOverruns = hwStats.rx_overruns;
            state.canBusState = static_cast<std::uint8_t>(hwStats.bus_state);
        }
        if (ok) {
            state.canTxFrames += 1U;
            state.canTxBytes += static_cast<std::uint32_t>(std::min<std::size_t>(can.dlc, can.data.size()));
            if (can.fdFrame) {
                state.canTxFdFrames += 1U;
            }
        } else {
            state.canTxErrors += 1U;
        }
        state.lastCanTick = xTaskGetTickCount();
        updateLastCanFrame(state, can, true);
        std::snprintf(state.lastCan, sizeof(state.lastCan), "TX %03lX %u %s %s",
                      static_cast<unsigned long>(can.id),
                      static_cast<unsigned>(can.dlc),
                      flags,
                      ok ? "OK" : "ERR");
    });
    return ok;
}

std::uint32_t uartFrameCount()
{
    return g_uartFrameCount.load(std::memory_order_relaxed);
}

std::uint32_t uartFrameOverflows()
{
    return g_uartFrameOverflows.load(std::memory_order_relaxed);
}

void resetUartFrameStats()
{
    g_uartFrameCount.store(0U, std::memory_order_relaxed);
    g_uartFrameOverflows.store(0U, std::memory_order_relaxed);
}

void uartBridgeLoop(Uart &uart, std::uint8_t channel)
{
    std::array<std::uint8_t, 256> buffer{};
    static UartParsers channels[2]{};
    auto &rx = channels[channel - 1U];
    DataOutputMode lastMode = DataOutputMode::AutoDetect;
    FixedBinaryTemplate lastFixed{};
    std::uint32_t lastBaud = 0U;
    UartBridgeChannel lastChannel = UartBridgeChannel::Uart1;
    bool modeInit = false;
    auto resetParsers = [&]() {
        rx.stm32 = Stm32UartParser{};
        rx.a55a = A55aForwarder{};
        rx.text = TextLineParser{};
        rx.textA55a.reset();
        rx.fixedA55a.reset();
        rx.frames.reset();
    };
    auto updateLastFramePreview = [&](const std::uint8_t *payload, std::size_t len) {
        char preview[64]{};
        std::size_t used = 0U;
        const std::size_t show = std::min<std::size_t>(len, 16U);
        for (std::size_t i = 0U; i < show && (used + 3U) < sizeof(preview); ++i) {
            const int n = std::snprintf(preview + used, sizeof(preview) - used, "%s%02X", (i == 0U) ? "" : " ",
                                        static_cast<unsigned>(payload[i]));
            if (n <= 0) {
                break;
            }
            used += static_cast<std::size_t>(n);
        }
        if (len > show && (used + 4U) < sizeof(preview)) {
            std::snprintf(preview + used, sizeof(preview) - used, "...");
        }
        if (used == 0U) {
            std::snprintf(preview, sizeof(preview), "(0B)");
        }
        withAppState([&](AppState &state) {
            std::snprintf(state.lastUartFrame, sizeof(state.lastUartFrame), "%s", preview);
        });
    };
    while (true) {
        UartBridgeChannel selected{};
        withAppState([&](const AppState &state) { selected = state.settings.uartChannel; });
        bool enabled = uartChannelEnabled(selected, channel);
#ifdef C5_DIAGNOSTICS
        enabled = enabled || benchEnabled(channel);
#endif
        if (!enabled) {
            if (modeInit) {
                resetParsers();
                modeInit = false;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        std::uint16_t received = 0U;
        const auto status = uart.read(ByteSpan(buffer.data(), buffer.size()), received, 20U);
        if ((status == Status::Ok) && (received > 0U)) {
#ifdef C5_DIAGNOSTICS
            if (benchReceive(channel, buffer.data(), received)) {
                resetParsers();
                modeInit = false;
                continue;
            }
#endif
            AppSettings curSettings{};
            withAppState([&](AppState &state) {
                curSettings = state.settings;
                state.uartLastReadStatus = static_cast<std::int32_t>(status);
                state.uartPhysicalRxBytes += static_cast<std::uint32_t>(received);
                if (channel == 1U) {
                    state.uart1PhysicalRxBytes += static_cast<std::uint32_t>(received);
                } else {
                    state.uart2PhysicalRxBytes += static_cast<std::uint32_t>(received);
                }
                updateUartPreview(state, buffer.data(), received);
                updateUartHardwareErrors(state);
            });
            const FixedBinaryTemplate curFixed = fixedTemplate(curSettings);
            UartFrameConfig frameCfg = curSettings.uartFrame;
            if (curSettings.dataMode == DataOutputMode::FixedBinToA55a) {
                frameCfg.enabled = false;
            }
            const bool frameChanged = rx.frames.configure(frameCfg);
            if (!modeInit || curSettings.dataMode != lastMode || !sameTemplate(curFixed, lastFixed) ||
                curSettings.uartBaud != lastBaud || curSettings.uartChannel != lastChannel || frameChanged) {
                modeInit = true;
                lastMode = curSettings.dataMode;
                lastFixed = curFixed;
                lastBaud = curSettings.uartBaud;
                lastChannel = curSettings.uartChannel;
                resetParsers();
                rx.frames.configure(frameCfg);
            }

            if (curSettings.dataMode == DataOutputMode::Raw) {
                sendRawBytes(buffer.data(), received);
                if (frameCfg.enabled) {
                    const auto counts = rx.frames.feed(buffer.data(), received, [&](const std::uint8_t *payload, std::size_t plen) {
                        updateLastFramePreview(payload, plen);
                    });
                    if (counts.frames > 0U) {
                        g_uartFrameCount.fetch_add(counts.frames, std::memory_order_relaxed);
                    }
                    if (counts.overflows > 0U) {
                        g_uartFrameOverflows.fetch_add(counts.overflows, std::memory_order_relaxed);
                    }
                }
            } else {
                if (!curSettings.strictPureData) {
                    consumeTextUartBytes(rx.text, buffer.data(), received);
                }
                if (curSettings.rawMirrorEnabled && curSettings.udpRawMirrorPort > 0U) {
                    static_cast<void>(udpSendBytesToPort(ByteView(buffer.data(), received), curSettings.udpRawMirrorPort));
                }
                if (curSettings.dataMode == DataOutputMode::A55a) {
                    static_cast<void>(sendA55aBytes(rx.a55a, buffer.data(), received));
                } else if (curSettings.dataMode == DataOutputMode::TextToA55a) {
                    const std::uint32_t prevErrs = rx.textA55a.parseErrors;
                    auto emitTextA55a = [&](const std::uint8_t *frame, std::size_t frameLen) {
                        udpSendBytes(ByteView(frame, frameLen));
                        withAppState([&](AppState &state) {
                            state.uartRxBytes += static_cast<std::uint32_t>(frameLen);
                            state.uartRxPackets += 1U;
                            state.uartA55aFrames += 1U;
                            state.lastUartTick = xTaskGetTickCount();
                            std::snprintf(state.lastUart, sizeof(state.lastUart), "TXT->A55A %luB",
                                          static_cast<unsigned long>(frameLen));
                        });
                    };
                    if (frameCfg.enabled) {
                        const auto counts = rx.frames.feed(buffer.data(), received, [&](const std::uint8_t *payload, std::size_t plen) {
                            updateLastFramePreview(payload, plen);
                            rx.textA55a.feed(payload, plen, emitTextA55a);
                            const std::uint8_t nl = static_cast<std::uint8_t>('\n');
                            rx.textA55a.feed(&nl, 1U, emitTextA55a);
                        });
                        if (counts.frames > 0U) {
                            g_uartFrameCount.fetch_add(counts.frames, std::memory_order_relaxed);
                        }
                        if (counts.overflows > 0U) {
                            g_uartFrameOverflows.fetch_add(counts.overflows, std::memory_order_relaxed);
                        }
                    } else {
                        rx.textA55a.feed(buffer.data(), received, emitTextA55a);
                    }
                    if (rx.textA55a.parseErrors > prevErrs) {
                        const std::uint32_t delta = rx.textA55a.parseErrors - prevErrs;
                        withAppState([&](AppState &state) { state.uartParseErrors += delta; });
                    }
                } else if (curSettings.dataMode == DataOutputMode::FixedBinToA55a) {
                    const std::uint32_t prevDrops = rx.fixedA55a.syncDrops;
                    const std::uint32_t prevErrs = rx.fixedA55a.parseErrors;
                    rx.fixedA55a.feed(buffer.data(), received, curFixed, [&](const std::uint8_t *frame, std::size_t frameLen) {
                        udpSendBytes(ByteView(frame, frameLen));
                        withAppState([&](AppState &state) {
                            state.uartRxBytes += static_cast<std::uint32_t>(frameLen);
                            state.uartRxPackets += 1U;
                            state.uartA55aFrames += 1U;
                            state.lastUartTick = xTaskGetTickCount();
                            std::snprintf(state.lastUart, sizeof(state.lastUart), "BIN->A55A %luB",
                                          static_cast<unsigned long>(frameLen));
                        });
                    });
                    if (rx.fixedA55a.syncDrops > prevDrops || rx.fixedA55a.parseErrors > prevErrs) {
                        const std::uint32_t dDrops = rx.fixedA55a.syncDrops - prevDrops;
                        const std::uint32_t dErrs = rx.fixedA55a.parseErrors - prevErrs;
                        withAppState([&](AppState &state) {
                            state.uartSyncDrops += dDrops;
                            state.uartParseErrors += dErrs;
                        });
                    }
                } else {
                    const bool stm32Matched = consumeStm32UartBytes(rx.stm32, buffer.data(), received);
                    if (!stm32Matched && rx.stm32.used == 0U) {
                        const bool a55aMatched = sendA55aBytes(rx.a55a, buffer.data(), received);
                        if (!a55aMatched && rx.a55a.used == 0U) {
                            sendRawBytes(buffer.data(), received);
                        }
                    }
                }
            }
        } else if (status != Status::Timeout) {
            withAppState([&](AppState &state) {
                state.uartLastReadStatus = static_cast<std::int32_t>(status);
                state.uartReadErrors += 1U;
                if (channel == 1U) {
                    state.uart1ReadErrors += 1U;
                } else {
                    state.uart2ReadErrors += 1U;
                }
                updateUartHardwareErrors(state);
            });
        }
        if (status != Status::Ok || !received) vTaskDelay(1);
    }
}

void uart1BridgeTask(void *)
{
    uartBridgeLoop(g_mcuUart1, 1U);
}

void uart2BridgeTask(void *)
{
    uartBridgeLoop(g_mcuUart2, 2U);
}

void canBridgeTask(void *)
{
    static CanDatagramBuilder datagram{};
    datagram.reset(1U);
    std::uint32_t frameSeq = 0U;
    TickType_t lastYieldTick = xTaskGetTickCount();
    while (true) {
        CanFrame message{};
        Status readStatus = Status::Timeout;
        if (g_canLock != nullptr) {
            xSemaphoreTake(g_canLock, portMAX_DELAY);
        }
        readStatus = g_can.read(message, 2U);
        if (readStatus != Status::Ok) {
            if (g_canLock != nullptr) {
                xSemaphoreGive(g_canLock);
            }
            AppSettings settings{};
            withAppState([&](const AppState &state) {
                settings = state.settings;
            });
            if (settings.canBinaryStream && datagram.pendingCount() > 0U) {
                datagram.flushIfAged(static_cast<std::uint64_t>(esp_timer_get_time()), [&](const std::uint8_t *pkt, std::size_t len) {
                    static_cast<void>(udpSendBytesToPort(ByteView(pkt, len), settings.udpCanPort));
                });
            }
            if (readStatus != Status::Timeout) {
                withAppState([&](AppState &state) {
                    state.canLastReadStatus = static_cast<std::int32_t>(readStatus);
                    state.canRxErrors += 1U;
                });
            }
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        AppSettings settings{};
        withAppState([&](const AppState &state) {
            settings = state.settings;
        });
        std::uint32_t batchFrames = 0U;
        std::uint32_t batchBytes = 0U;
        std::uint32_t batchFdFrames = 0U;
        CanFrame lastFrame = message;

        for (std::uint32_t pass = 0U; pass < 32U; ++pass) {
            if (pass > 0U) {
                readStatus = g_can.read(message, 0U);
                if (readStatus != Status::Ok) {
                    break;
                }
            }
#ifdef C5_DIAGNOSTICS
            benchCanReceive(message);
#endif
            lastFrame = message;
            const std::uint8_t count = message.remoteFrame ? 0U : static_cast<std::uint8_t>(std::min<std::size_t>(message.dlc, message.data.size()));
            batchFrames += 1U;
            batchBytes += count;
            if (message.fdFrame) {
                batchFdFrames += 1U;
            }

            if (settings.canBinaryStream) {
                CanDatagramRecord rec{};
                rec.timestampUs = static_cast<std::uint64_t>(esp_timer_get_time());
                rec.frameSeq = ++frameSeq;
                rec.id = message.id;
                rec.bus = 0U;
                rec.extended = message.extendedId;
                rec.remote = message.remoteFrame;
                rec.fd = message.fdFrame;
                rec.brs = message.bitrateSwitch;
                rec.rawDlc = message.dlc;
                rec.payloadLen = count;
                if (count > 0U) {
                    std::copy_n(message.data.begin(), count, rec.data.begin());
                }
                datagram.push(rec, [&](const std::uint8_t *pkt, std::size_t len) {
                    static_cast<void>(udpSendBytesToPort(ByteView(pkt, len), settings.udpCanPort));
                });
            } else {
                char line[kCanRxUdpLineCapacity]{};
                char dataText[3U * 64U + 1U]{};
                int dataUsed = 0;
                bool lineOk = true;
                for (std::size_t i = 0U; i < count && lineOk; ++i) {
                    const int wrote = std::snprintf(dataText + dataUsed,
                                                    sizeof(dataText) - static_cast<std::size_t>(dataUsed),
                                                    "%s%02X",
                                                    (i == 0U) ? "" : " ",
                                                    static_cast<unsigned>(message.data[i]));
                    if (wrote < 0 || static_cast<std::size_t>(wrote) >= (sizeof(dataText) - static_cast<std::size_t>(dataUsed))) {
                        lineOk = false;
                        break;
                    }
                    dataUsed += wrote;
                }
                int used = std::snprintf(line, sizeof(line), "can_rx,id=0x%03lX,len=%u,fd=%u,brs=%u,data=%s\n",
                                         static_cast<unsigned long>(message.id),
                                         static_cast<unsigned>(message.dlc),
                                         message.fdFrame ? 1U : 0U,
                                         message.bitrateSwitch ? 1U : 0U,
                                         dataText);
                if (lineOk && used > 0 && static_cast<std::size_t>(used) < sizeof(line)) {
                    udpSendText(line);
                }
            }
        }
        if (g_canLock != nullptr) {
            xSemaphoreGive(g_canLock);
        }
        if (settings.canBinaryStream && datagram.pendingCount() > 0U) {
            datagram.flushIfAged(static_cast<std::uint64_t>(esp_timer_get_time()), [&](const std::uint8_t *pkt, std::size_t len) {
                static_cast<void>(udpSendBytesToPort(ByteView(pkt, len), settings.udpCanPort));
            });
        }
        withAppState([&](AppState &state) {
            state.canLastReadStatus = static_cast<std::int32_t>(Status::Ok);
            state.canRxFrames += batchFrames;
            state.canRxBytes += batchBytes;
            state.canRxFdFrames += batchFdFrames;
            state.lastCanTick = xTaskGetTickCount();
            updateLastCanFrame(state, lastFrame, false);
            char flags[4]{};
            formatCanFrameFlags(lastFrame, flags);
            std::snprintf(state.lastCan, sizeof(state.lastCan), "RX %03lX %u %s",
                          static_cast<unsigned long>(lastFrame.id),
                          static_cast<unsigned>(lastFrame.dlc),
                          flags);
        });
        const TickType_t nowTick = xTaskGetTickCount();
        if ((nowTick - lastYieldTick) >= pdMS_TO_TICKS(5)) {
            lastYieldTick = nowTick;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

} // namespace wireless_serial
