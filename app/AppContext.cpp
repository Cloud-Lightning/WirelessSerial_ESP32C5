#include "AppContext.hpp"

extern "C" {
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}

namespace wireless_serial {

AppState g_appState;
SemaphoreHandle_t g_appStateLock = nullptr;
SemaphoreHandle_t g_udpLock = nullptr;
SemaphoreHandle_t g_canLock = nullptr;
volatile bool g_networkSwitching = false;
volatile bool g_mediaUploadActive = false;

Gpio g_statusLed(GpioId::Led);
PanelInput g_encoderA{GPIO_NUM_8};
PanelInput g_encoderB{GPIO_NUM_7};
PanelInput g_encoderSwitch{GPIO_NUM_24};
PanelInput g_key1{GPIO_NUM_27};
Gpio g_lcdCs(GpioId::LcdCs);
Gpio g_lcdDc(GpioId::LcdDc);
Gpio g_lcdReset(GpioId::LcdReset);
Gpio g_lcdBacklight(GpioId::LcdBacklight);
Pwm g_lcdBacklightPwm(PwmId::Ledc0);
Spi g_lcdSpi(SpiId::Lcd);
Uart g_mcuUart1(UartId::Mcu);
Uart g_mcuUart2(UartId::Mcu2);
UsbSerialJtag g_usbDebug(UsbSerialJtagId::UsbSerialJtag);
Can g_can(CanId::Can0);
NvsService g_nvs;
WifiService g_wifi;
UdpSocket g_udp;
St7735 g_lcd(g_lcdSpi,
             g_lcdCs,
             g_lcdDc,
             &g_lcdReset,
             nullptr,
             kDisplayWidth,
             kDisplayHeight,
             0xA8U,
             kDisplayXOffset,
             kDisplayYOffset,
             kDisplaySpiHz,
             displayDelayMs);
DeviceUpdate g_ota;

void initAppState()
{
    if (g_appStateLock == nullptr) {
        g_appStateLock = xSemaphoreCreateMutex();
    }
    if (g_udpLock == nullptr) {
        g_udpLock = xSemaphoreCreateMutex();
    }
    if (g_canLock == nullptr) {
        g_canLock = xSemaphoreCreateMutex();
    }
    static bool loaded = false;
    if (!loaded) {
        AppSettings settings{};
        static_cast<void>(loadAppSettings(settings));
        withAppState([&](AppState &state) {
            state.settings = settings;
            state.band = settings.wifiBand;
            state.page = settings.page;
        });
        loaded = true;
    }
}

AppState copyAppState()
{
    AppState snapshot{};
    if (g_appStateLock != nullptr) {
        xSemaphoreTake(g_appStateLock, portMAX_DELAY);
    }
    snapshot = g_appState;
    if (g_appStateLock != nullptr) {
        xSemaphoreGive(g_appStateLock);
    }
    return snapshot;
}

void displayDelayMs(std::uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void initGpio()
{
    const auto ledStatus = g_statusLed.initOutput();
    g_statusLed.write(false);
    const auto backlightStatus = g_lcdBacklight.initOutput();
    g_lcdBacklight.write(false);
    const auto encAStatus = g_encoderA.initInput(GpioPull::Up);
    const auto encBStatus = g_encoderB.initInput(GpioPull::Up);
    const auto encSwStatus = g_encoderSwitch.initInput(GpioPull::Up);
    const auto key1Status = g_key1.initInput(GpioPull::Up);
    ESP_LOGI(kTag,
             "gpio init led_io4=%d lcd_bl=%d enc_a_in_io8=%d enc_b_in_io7=%d enc_sw_io24=%d key_io27=%d led=%d bl=%d enc_a=%d enc_b=%d enc_sw=%d key=%d active_low=1",
             static_cast<int>(ledStatus),
             static_cast<int>(backlightStatus),
             static_cast<int>(encAStatus),
             static_cast<int>(encBStatus),
             static_cast<int>(encSwStatus),
             static_cast<int>(key1Status),
             g_statusLed.read() ? 1 : 0,
             g_lcdBacklight.read() ? 1 : 0,
             g_encoderA.read() ? 1 : 0,
             g_encoderB.read() ? 1 : 0,
             g_encoderSwitch.read() ? 1 : 0,
             g_key1.read() ? 1 : 0);
}

void debugUsbWrite(const char *text)
{
    if (text == nullptr) {
        return;
    }
    if (g_usbDebug.init() == Status::Ok) {
        static_cast<void>(g_usbDebug.write(std::string_view(text), 20U));
    }
}

} // namespace wireless_serial
