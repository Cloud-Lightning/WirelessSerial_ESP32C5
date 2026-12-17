#ifndef WIRELESS_SERIAL_APP_CONTEXT_HPP
#define WIRELESS_SERIAL_APP_CONTEXT_HPP

#include "AppConfig.hpp"
#include "AppSettings.hpp"

#include "Can.hpp"
#include "Gpio.hpp"
#include "DeviceUpdate.hpp"
#include "NvsService.hpp"
#include "driver/gpio.h"
#include "Pwm.hpp"
#include "Spi.hpp"
#include "St7735.hpp"
#include "UdpSocket.hpp"
#include "Uart.hpp"
#include "UsbSerialJtag.hpp"
#include "WifiService.hpp"

#include <cstdint>
#include <array>
#include <utility>

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
}

namespace wireless_serial {

struct AppState {
    WifiBand band = WifiBand::Ghz2;
    ScreenPage page = ScreenPage::Status;
    AppSettings settings{};
    bool wifiStarted = false;
    bool apStarted = false;
    bool staConnected = false;
    bool canStarted = false;
    bool displayStarted = false;
    bool otaStarted = false;
    bool ledSelfTestActive = false;
    int apClients = 0;
    std::uint32_t uartPhysicalRxBytes = 0;
    std::uint32_t uart1PhysicalRxBytes = 0;
    std::uint32_t uart2PhysicalRxBytes = 0;
    std::uint32_t uartRxBytes = 0;
    std::uint32_t uartTxBytes = 0;
    std::uint32_t uartRxPackets = 0;
    std::uint32_t uartTxPackets = 0;
    std::uint32_t uartStm32Frames = 0;
    std::uint32_t uartStm32PhaseA = 0;
    std::uint32_t uartStm32PhaseB = 0;
    std::uint32_t uartStm32PhaseC = 0;
    bool uartStm32LastValid = false;
    std::uint32_t uartA55aFrames = 0;
    std::uint32_t uartRawPackets = 0;
    std::uint32_t uartTextFrames = 0;
    std::uint32_t uartG431StatusFrames = 0;
    std::uint32_t uartG431CanFrames = 0;
    bool uartG431CanStatusValid = false;
    std::uint32_t uartG431CanRxFrames = 0;
    std::uint32_t uartG431CanTxFrames = 0;
    std::uint32_t uartG431CanErrors = 0;
    std::uint32_t uartG431CanRxBytes = 0;
    std::uint32_t uartG431CanTxBytes = 0;
    std::uint32_t uartG431CanRxFdFrames = 0;
    std::uint32_t uartG431CanTxFdFrames = 0;
    std::uint32_t uartG431CanLastId = 0;
    std::uint32_t uartG431CanFilterStart = 0;
    std::uint32_t uartG431CanFilterEnd = 0;
    std::uint32_t uartG431CanFilterDrops = 0;
    std::uint32_t uartG431CanFilterLastId = 0;
    std::uint32_t uartG431CanTxQueue = 0;
    std::uint32_t uartG431CanTxQueueDrops = 0;
    std::uint8_t uartG431CanLastDlc = 0;
    std::uint8_t uartG431CanLastLen = 0;
    std::uint8_t uartG431CanFilterLastLen = 0;
    bool uartG431CanFilterExt = false;
    bool uartG431CanHwFilter = false;
    char uartG431CanBus[12] = "-";
    char uartG431CanFilter[8] = "-";
    char uartG431CanLastFlags[4] = "---";
    char uartG431CanLastData[96] = "-";
    std::uint32_t uartSyncDrops = 0;
    std::uint32_t uartParseErrors = 0;
    std::uint32_t uartReadErrors = 0;
    std::uint32_t uart1ReadErrors = 0;
    std::uint32_t uart2ReadErrors = 0;
    std::uint32_t uartWriteErrors = 0;
    std::uint32_t uartHwFrameErrors = 0;
    std::uint32_t uartHwParityErrors = 0;
    std::uint32_t uartHwFifoOverflows = 0;
    std::uint32_t uartHwBufferFull = 0;
    std::int32_t uartLastInitStatus = 0;
    std::int32_t uartLastReadStatus = 0;
    std::int32_t uartLastWriteStatus = 0;
    std::uint32_t lastUartTick = 0;
    std::uint32_t canRxFrames = 0;
    std::uint32_t canTxFrames = 0;
    std::uint32_t canRxBytes = 0;
    std::uint32_t canTxBytes = 0;
    std::uint32_t canRxFdFrames = 0;
    std::uint32_t canTxFdFrames = 0;
    std::uint32_t canFeatures = 0;
    std::uint32_t canRxErrors = 0;
    std::uint32_t canTxErrors = 0;
    std::uint32_t canTxEnqueued = 0;
    std::uint32_t canTxHwDone = 0;
    std::uint32_t canTxHwErrors = 0;
    std::uint32_t canBusErrors = 0;
    std::uint32_t canRxOverruns = 0;
    std::uint8_t canBusState = 0;
    std::int32_t canLastInitStatus = 0;
    std::int32_t canLastReadStatus = 0;
    std::int32_t canLastWriteStatus = 0;
    std::uint32_t lastCanTick = 0;
    bool canLastValid = false;
    bool canLastTx = false;
    std::uint32_t canLastId = 0;
    std::uint8_t canLastDlc = 0;
    std::uint8_t canLastPayloadBytes = 0;
    bool canLastExtended = false;
    bool canLastRemote = false;
    bool canLastFd = false;
    bool canLastBrs = false;
    std::array<std::uint8_t, 64> canLastData{};
    std::uint32_t uiFramesPerSec = 0;
    std::uint32_t uiLoopFrames = 0;
    std::uint32_t uiFlushErrors = 0;
    std::uint32_t uiHandlerLastUs = 0;
    std::uint32_t uiHandlerAvgUs = 0;
    std::uint32_t uiHandlerMaxUs = 0;
    std::uint32_t uiSlowFramesPerSec = 0;
    std::uint32_t uiTickLastMs = 0;
    std::uint32_t uiTickClampFramesPerSec = 0;
    std::uint32_t uiLateFramesPerSec = 0;
    std::uint32_t uiLateMaxMs = 0;
    std::uint32_t uiRebuildsPerSec = 0;
    std::uint32_t uiSelectionRefreshesPerSec = 0;
    std::uint32_t uiHeapFreeBytes = 0;
    std::uint32_t uiHeapMinFreeBytes = 0;
    std::uint32_t uiLvglFreePct = 0;
    std::uint32_t uiTaskStackMinWords = 0;
    char ip[16] = "192.168.4.1";
    char lastUart[64] = "-";
    char uartPreview[64] = "-";
    char lastUartTextType[16] = "-";
    char lastUartText[64] = "-";
    char lastUartFrame[64] = "-";
    char lastCan[64] = "-";
    bool wifiPresetSwitching = false;
    char wifiLastSwitch[64] = "idle";
};

extern AppState g_appState;
extern SemaphoreHandle_t g_appStateLock;
extern SemaphoreHandle_t g_udpLock;
extern SemaphoreHandle_t g_canLock;
extern volatile bool g_networkSwitching;
extern volatile bool g_mediaUploadActive;

extern Gpio g_statusLed;
// The generic Clight profile has no GPIO27 key or named encoder pins.
struct PanelInput {
    gpio_num_t pin;
    Status initInput(GpioPull) const {
        gpio_config_t config{};
        config.pin_bit_mask = 1ULL << pin;
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        return gpio_config(&config) == ESP_OK ? Status::Ok : Status::Error;
    }
    bool read() const { return gpio_get_level(pin) != 0; }
};
extern PanelInput g_encoderA, g_encoderB, g_encoderSwitch, g_key1;
extern Gpio g_lcdCs;
extern Gpio g_lcdDc;
extern Gpio g_lcdReset;
extern Gpio g_lcdBacklight;
extern Pwm g_lcdBacklightPwm;
extern Spi g_lcdSpi;
extern Uart g_mcuUart1;
extern Uart g_mcuUart2;
extern UsbSerialJtag g_usbDebug;
extern Can g_can;
extern NvsService g_nvs;
extern WifiService g_wifi;
extern UdpSocket g_udp;
extern St7735 g_lcd;
extern DeviceUpdate g_ota;

void initAppState();
AppState copyAppState();
void displayDelayMs(std::uint32_t ms);
void initGpio();
void debugUsbWrite(const char *text);

template <typename Fn>
void withAppState(Fn &&fn)
{
    if (g_appStateLock != nullptr) {
        xSemaphoreTake(g_appStateLock, portMAX_DELAY);
    }
    std::forward<Fn>(fn)(g_appState);
    if (g_appStateLock != nullptr) {
        xSemaphoreGive(g_appStateLock);
    }
}

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_CONTEXT_HPP */
