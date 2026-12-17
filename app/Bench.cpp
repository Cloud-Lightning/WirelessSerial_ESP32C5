#include "Bench.hpp"
#include "AppBridge.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"
#include "AppUi.hpp"
#include "driver/usb_serial_jtag.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include <atomic>
#include <cstdio>
#include <cstring>

namespace wireless_serial {
namespace {
std::atomic<unsigned> active{0};
portMUX_TYPE statsLock = portMUX_INITIALIZER_UNLOCKED;
unsigned bytes, checksum, packets, initialErrors;
unsigned initialDrops, initialRetries;
int64_t started, lastByte;
bool relay;
std::uint32_t canTag, canMask, canDuplicates;
bool canTesting;
std::uint32_t echoToken, echoCount, echoFailed;
int64_t echoDeadline;
int64_t testDurationUs = 30000000;
void testUart0() {
    constexpr char ping[] = "ROTOR:U0\n";
    const auto *payload = reinterpret_cast<const std::uint8_t *>(ping);
    constexpr auto length = sizeof(ping) - 1;
    std::uint32_t actual = 0;
    if (uart_get_baudrate(UART_NUM_0, &actual) != ESP_OK || actual < 152064 || actual > 155136) {
        ESP_LOGI(kTag, "U0_RESULT ok=0 baud=%lu", (unsigned long)actual);
        return;
    }
    bytes = checksum = packets = 0;
    relay = false;
    active.store(2);
    vTaskDelay(pdMS_TO_TICKS(80));
    const bool sent = g_mcuUart2.write(ByteView(payload, length)) == Status::Ok;
    vTaskDelay(pdMS_TO_TICKS(300));
    active.store(0);
    portENTER_CRITICAL(&statsLock);
    const auto n = bytes, crc = checksum;
    portEXIT_CRITICAL(&statsLock);
    const bool ok = sent && n == length && crc == esp_rom_crc32_le(0, payload, length);
    ESP_LOGI(kTag, "U0_RESULT ok=%d baud=%lu sent=%d bytes=%u crc=%08x",
             ok, (unsigned long)actual, sent, n, crc);
}
void report() {
    portENTER_CRITICAL(&statsLock);
    const auto n = bytes, crc = checksum, p = packets;
    const auto duration = lastByte - started;
    portEXIT_CRITICAL(&statsLock);
    ESP_LOGI(kTag,"TEST_RESULT bytes=%u crc=%08x packets=%u errors=%u us=%lld drops=%u retries=%u hwm=%u oldest_ms=%u max_send_us=%u send_fail=%u",
             n,crc,p,relay ? rawForwardErrors() - initialErrors : 0U,(long long)duration,
             relay ? rawQueueDrops() - initialDrops : 0U,relay ? rawSendRetries() - initialRetries : 0U,
             relay ? rawQueueHighWater() : 0U, relay ? rawOldestAgeMs() : 0U,
             relay ? rawMaxSendUs() : 0U, relay ? rawSendFailures() : 0U);
}
void stop() {
    unsigned ch = active.exchange(0);
    if (ch) {
        vTaskDelay(pdMS_TO_TICKS(30));
        uart_set_baudrate(ch == 1 ? UART_NUM_1 : UART_NUM_0,copyAppState().settings.uartBaud);
    }
    report();
}
void command(const char *line) {
    unsigned ch, baud, udp, secs = 30;
    if (!std::strcmp(line,"PANEL")) startDisplayTest();
    else if (!std::strcmp(line,"SLIDE")) testPageSlide(false);
    else if (!std::strcmp(line,"BACK")) testPageSlide(true);
    else if (!std::strcmp(line,"MENUTEST")) startMenuWalkthroughTest();
    else if (std::sscanf(line,"NAV %u",&ch) == 1) injectUiEvent(static_cast<int>(ch));
    else if (!std::strcmp(line,"STATS")) report();
    else if (!std::strcmp(line,"END")) stop();
    else if (std::sscanf(line,"ECHO %x %u",&udp,&secs) >= 1 && udp && !active && copyAppState().staConnected) {
        if (secs < 5U) secs = 5U;
        if (secs > 90U) secs = 90U;
        if (xSemaphoreTake(g_udpLock, pdMS_TO_TICKS(100)) != pdTRUE) return;
        echoToken = udp;
        echoCount = echoFailed = 0;
        echoDeadline = esp_timer_get_time() + static_cast<int64_t>(secs) * 1000000LL;
        xSemaphoreGive(g_udpLock);
        ESP_LOGI(kTag,"ECHO_READY token=%08x secs=%u",udp,secs);
    } else if (!std::strcmp(line,"ECHO_END")) {
        if (xSemaphoreTake(g_udpLock, pdMS_TO_TICKS(100)) != pdTRUE) return;
        echoDeadline = 0;
        const auto count = echoCount, failures = echoFailed;
        xSemaphoreGive(g_udpLock);
        ESP_LOGI(kTag,"ECHO_RESULT received=%lu failed=%lu",(unsigned long)count,(unsigned long)failures);
    } else if (!std::strcmp(line,"STATE")) {
        const auto s = copyAppState();
        ESP_LOGI(kTag,"BOARD ip=%s sta=%d ap=%d mode=%u baud=%lu uart=%u can=%d fd=%d n=%lu d=%lu udp=%u/%u heap=%lu",
            s.ip,s.staConnected,s.apStarted,unsigned(s.settings.wifiMode),(unsigned long)s.settings.uartBaud,
            unsigned(s.settings.uartChannel),s.canStarted,s.settings.canFdEnabled,
            (unsigned long)s.settings.canNominalBitrate,(unsigned long)s.settings.canDataBitrate,
            s.settings.udpLocalPort,s.settings.udpRemotePort,(unsigned long)s.uiHeapFreeBytes);
    } else if (!std::strcmp(line,"JOIN") && !g_networkSwitching && !copyAppState().staConnected) {
        requestWifiModeApply(WifiMode::ApSta,WifiBand::Ghz5);
    } else if (!std::strcmp(line,"U0TEST") && !active) {
        testUart0();
    } else if (!std::strcmp(line,"CANTEST") && !active && copyAppState().canStarted) {
        CanFrame frame{};
        frame.id = 0x652;
        frame.dlc = 8;
        frame.data[0] = 0xC5;
        frame.data[1] = 0x5A;
        const auto tag = static_cast<std::uint32_t>(esp_timer_get_time());
        std::memcpy(frame.data.data() + 4, &tag, sizeof(tag));
        portENTER_CRITICAL(&statsLock);
        canTag = tag;
        canMask = canDuplicates = 0;
        canTesting = true;
        portEXIT_CRITICAL(&statsLock);
        unsigned ok = 0;
        for (unsigned i=0;i<32;++i) {
            frame.data[2] = i;
            frame.data[3] = i ^ 0xff;
            if (sendCanCommand(frame)) ++ok;
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        vTaskDelay(pdMS_TO_TICKS(250));
        portENTER_CRITICAL(&statsLock);
        canTesting = false;
        const auto mask = canMask, duplicates = canDuplicates;
        portEXIT_CRITICAL(&statsLock);
        const auto s = copyAppState();
        ESP_LOGI(kTag,"CAN_RESULT sent=%u mask=%08lx duplicates=%lu ok=%d tx_enq=%lu tx_hw_done=%lu bus_err=%lu bus_state=%u",ok,
                 (unsigned long)mask,(unsigned long)duplicates,ok == 32 && mask == UINT32_MAX && !duplicates,
                 (unsigned long)s.canTxEnqueued,(unsigned long)s.canTxHwDone,
                 (unsigned long)s.canBusErrors,(unsigned)s.canBusState);
    } else if (std::sscanf(line,"RX %u %u %u %u",&ch,&baud,&udp,&secs) >= 3 && !active
               && (ch == 1 || ch == 2) && baud >= 9600 && baud <= 3000000 && udp <= 1) {
        if (secs < 5U) secs = 5U;
        if (secs > 90U) secs = 90U;
        testDurationUs = static_cast<int64_t>(secs) * 1000000LL;
        const auto port = ch == 1 ? UART_NUM_1 : UART_NUM_0;
        if (uart_set_baudrate(port,baud) != ESP_OK) return;
        bytes = checksum = packets = 0;
        if (udp) resetRawTelemetry();
        initialErrors = rawForwardErrors();
        initialDrops = rawQueueDrops();
        initialRetries = rawSendRetries();
        started = lastByte = esp_timer_get_time();
        relay = udp;
        active.store(ch);
        std::uint32_t actual = 0;
        uart_get_baudrate(port,&actual);
        ESP_LOGI(kTag,"TEST_READY ch=%u baud=%u udp=%u secs=%u actual=%lu",ch,baud,udp,secs,(unsigned long)actual);
    }
}
}
// Called under g_udpLock. Consume stale test packets too so they never reach the MCU.
bool benchUdpEcho(const char *data, std::size_t length, const std::array<std::uint8_t,4> &source,
                  std::uint16_t port) {
    if (length < 16 || std::memcmp(data,"ROTORUDP",8) != 0) return false;
    std::uint32_t token;
    std::memcpy(&token, data+8, sizeof(token));
    if (token == echoToken && esp_timer_get_time() < echoDeadline) {
        ++echoCount;
        const ByteView payload(reinterpret_cast<const std::uint8_t *>(data),length);
        if (g_udp.writeTo(payload, source, port) != Status::Ok) ++echoFailed;
    }
    return true;
}
void benchCanReceive(const CanFrame &frame) {
    if (frame.id != 0x653 || frame.extendedId || frame.remoteFrame || frame.fdFrame || frame.dlc != 8 ||
        frame.data[0] != 0xc5 || frame.data[1] != 0x5a || frame.data[2] >= 32 ||
        (frame.data[2] ^ frame.data[3]) != 0xff) return;
    std::uint32_t tag;
    std::memcpy(&tag, frame.data.data() + 4, sizeof(tag));
    const auto bit = 1U << frame.data[2];
    portENTER_CRITICAL(&statsLock);
    if (canTesting && tag == canTag) {
        if (canMask & bit) ++canDuplicates;
        canMask |= bit;
    }
    portEXIT_CRITICAL(&statsLock);
}
bool benchEnabled(unsigned channel) { return active.load() == channel; }
bool benchReceive(unsigned channel, const std::uint8_t *data, unsigned count) {
    if (!benchEnabled(channel)) return false;
    const auto now = esp_timer_get_time();
    const auto crc = esp_rom_crc32_le(checksum,data,count);
    if (relay) queueRawBytes(ByteView(data,count));
    portENTER_CRITICAL(&statsLock);
    if (bytes == 0) started = now;
    bytes += count;
    checksum = crc;
    ++packets;
    lastByte = now;
    portEXIT_CRITICAL(&statsLock);
    return true;
}
void benchTask(void *) {
    char text[64]{};
    unsigned used = 0;
    int64_t deadline = 0;
    while (true) {
        char buf[64];
        const int n = usb_serial_jtag_read_bytes(buf,sizeof(buf),pdMS_TO_TICKS(100));
        for (int i=0;i<n;++i) {
            if (buf[i] == '\n') {
                text[used] = 0;
                command(text);
                if (active && !deadline) deadline = esp_timer_get_time() + testDurationUs;
                if (!active) deadline = 0;
                used = 0;
            } else if (buf[i] != '\r' && used < sizeof(text)-1) text[used++] = buf[i];
        }
        if (deadline && esp_timer_get_time() >= deadline) { stop(); deadline = 0; }
        if (n < 0) vTaskDelay(pdMS_TO_TICKS(100));
    }
}
}
