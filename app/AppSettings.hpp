#ifndef WIRELESS_SERIAL_APP_SETTINGS_HPP
#define WIRELESS_SERIAL_APP_SETTINGS_HPP

#include "AppConfig.hpp"
#include "UartFrameParser.hpp"

#include <cstddef>
#include <cstdint>

namespace wireless_serial {

enum class UartBridgeChannel : std::uint8_t {
    Uart1 = 0U,
    Uart0 = 1U,
    Both = 2U,
};

struct WifiPreset {
    bool used = false;
    char ssid[33] = {};
    char password[65] = {};
};

constexpr std::size_t kMaxWifiPresets = 5U;

struct AppSettings {
    WifiBand wifiBand = kWifiPrefer5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
    WifiMode wifiMode = WifiMode::ApSta;
    std::uint32_t uartBaud = kDefaultMcuUartBaud;
    UartBridgeChannel uartChannel = UartBridgeChannel::Uart1;
    DataOutputMode dataMode = DataOutputMode::AutoDetect;
    bool canFdEnabled = kCanFdEnabled;
    bool canBitrateSwitch = kCanBitrateSwitch;
    std::uint32_t canNominalBitrate = kCanNominalBitrate;
    std::uint32_t canDataBitrate = kCanDataBitrate;
    std::uint8_t brightness = 100U;
    std::uint8_t animation = 75U;
    std::uint8_t idleTimeoutSec = 15U;
    UiTheme theme = UiTheme::Sky;
    bool lightTheme = true;
    bool bootMediaEnabled = false;
    std::uint8_t mediaSource = 2U;
    std::uint8_t bootMediaSource = 2U;
    ScreenPage page = ScreenPage::Status;
    char wifiSsid[33] = "X";
    char wifiPassword[65] = "12345678";
    char apSsid[33] = "Rotor-C5";
    char viewMediaGifFile[40] = "zio.wsa";
    char viewMediaBmpFile[40] = "zio.bmp";
    char mediaGifFile[40] = "zio.wsa";
    char mediaBmpFile[40] = "zio.bmp";
    char bootMediaGifFile[40] = "zio.wsa";
    char bootMediaBmpFile[40] = "zio.bmp";
    std::uint8_t udpRemoteIp[4] = {255U, 255U, 255U, 255U};
    std::uint16_t udpLocalPort = kUdpLocalPort;
    std::uint16_t udpRemotePort = kUdpRemotePort;
    std::uint16_t udpCanPort = kUdpCanPort;
    std::uint16_t udpRawMirrorPort = kUdpRawMirrorPort;
    bool rawMirrorEnabled = false;
    bool strictPureData = false;
    UartFrameConfig uartFrame{};
    bool canListenOnly = false;
    bool canBinaryStream = true;
    bool canFilterEnabled = false;
    bool canFilterExt = false;
    std::uint32_t canFilterStart = 0x100U;
    std::uint32_t canFilterEnd = 0x10FU;
    std::uint8_t fixedFrameLen = 8U;
    std::uint8_t fixedSampleType = 0U;
    std::uint8_t fixedChannels = 8U;
    bool fixedBigEndian = false;
    std::uint8_t fixedSyncLen = 0U;
    std::uint8_t fixedSyncBytes[4] = {0U, 0U, 0U, 0U};
    std::uint8_t fixedTailLen = 0U;
    std::uint8_t fixedTailBytes[4] = {0U, 0U, 0U, 0U};
    std::uint8_t apIp[4] = {192U, 168U, 4U, 1U};
    bool phoneMirrorEnabled = false;
    std::uint8_t phoneMirrorIp[4] = {0U, 0U, 0U, 0U};
    WifiPreset wifiPresets[kMaxWifiPresets]{};
};

inline ScreenPage sanitizeRestorablePage(std::uint8_t raw)
{
    switch (static_cast<ScreenPage>(raw)) {
    case ScreenPage::Status:
    case ScreenPage::Wifi:
    case ScreenPage::Uart:
    case ScreenPage::Data:
    case ScreenPage::Ip:
    case ScreenPage::Can:
    case ScreenPage::Pinout:
    case ScreenPage::InfoOta:
    case ScreenPage::Ota:
    case ScreenPage::Media:
    case ScreenPage::AboutInfo:
    case ScreenPage::Style:
    case ScreenPage::CommHub:
    case ScreenPage::ToolHub:
        return static_cast<ScreenPage>(raw);
    case ScreenPage::MediaPreview:
    default:
        return ScreenPage::Status;
    }
}

bool loadAppSettings(AppSettings &settings);
std::uint32_t uartFrameCount();
std::uint32_t uartFrameOverflows();
void resetUartFrameStats();
bool saveAppSettings(const AppSettings &settings);
void requestSaveAppSettings();
void flushPendingSettingsSave(bool force = false);
const char *dataModeName(DataOutputMode mode);
const char *uartChannelName(UartBridgeChannel channel);
bool parseUiTheme(const char *text, UiTheme &out);
std::uint32_t nextBaudrate(std::uint32_t current, int direction);
void formatIp(const std::uint8_t (&ip)[4], char *buffer, std::size_t size);
void copyDefaultIp(std::uint8_t (&dst)[4], const std::uint8_t (&src)[4]);

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_SETTINGS_HPP */
