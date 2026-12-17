#ifndef WIRELESS_SERIAL_APP_CONFIG_HPP
#define WIRELESS_SERIAL_APP_CONFIG_HPP

#include <cstdint>

namespace wireless_serial {

constexpr const char *kTag = "wireless-udp";

constexpr int kDefaultMcuUartBaud = 115200;
constexpr bool kLedSelfTestMode = false;
constexpr bool kEnableUartBridge = !kLedSelfTestMode;
constexpr bool kEnableSecondUartBridge = !kLedSelfTestMode;
constexpr bool kEnableCanBridge = !kLedSelfTestMode;
constexpr bool kEnableUdpRx = !kLedSelfTestMode;
constexpr bool kEnableNetworkStartup = true;
constexpr bool kLedActiveHigh = true;

constexpr int kUdpLocalPort = 1341;
constexpr int kUdpRemotePort = 1340;
constexpr int kUdpCanPort = 1343;
constexpr int kUdpRawMirrorPort = 1344;
constexpr const char *kUdpRemoteIp = "255.255.255.255";
constexpr const char *kWifiSsid = "X";
constexpr const char *kWifiPassword = "12345678";
constexpr std::uint32_t kWifiConnectTimeoutMs = 45000U;
constexpr bool kWifiPrefer5g = false;
constexpr bool kWifiForce5g = false;
constexpr std::int8_t kWifiTxPowerQuarterDbm = 28;

constexpr bool kCanFdEnabled = true;
constexpr bool kCanBitrateSwitch = true;
constexpr std::uint32_t kCanNominalBitrate = 1000000U;
constexpr std::uint32_t kCanDataBitrate = 5000000U;

constexpr int kDisplayWidth = 128;
constexpr int kDisplayHeight = 128;
constexpr int kDisplayXOffset = 3;
constexpr int kDisplayYOffset = 2;
constexpr std::uint32_t kDisplaySpiHz = 40000000U;

enum class WifiBand : std::uint8_t {
    Ghz2,
    Ghz5,
};

enum class WifiMode : std::uint8_t {
    Ap,
    Sta,
    ApSta,
    Off,
};

enum class ScreenPage : std::uint8_t {
    Status,
    Wifi,
    Uart,
    Data,
    Ip,
    Can,
    Pinout,
    InfoOta,
    Ota,
    Media,
    AboutInfo,
    Style,
    MediaPreview,
    CommHub,
    ToolHub,
    MainMenu,
};

enum class DataOutputMode : std::uint8_t {
    Raw = 0U,
    A55a = 1U,
    AutoDetect = 2U,
    TextToA55a = 3U,
    FixedBinToA55a = 4U,
};

enum class UiTheme : std::uint8_t {
    Sky = 0U,
    Pearl = 1U,
    Apricot = 2U,
    Lilac = 3U,
    Ocean = 4U,
    Graphite = 5U,
    Mint = 6U,
};

constexpr std::uint8_t kUiThemeCount = 7U;

inline constexpr bool isDarkTheme(UiTheme theme)
{
    return (theme == UiTheme::Ocean) || (theme == UiTheme::Graphite);
}

inline constexpr const char *themeName(UiTheme theme)
{
    switch (theme) {
    case UiTheme::Sky: return "Sky";
    case UiTheme::Pearl: return "Pearl";
    case UiTheme::Apricot: return "Apricot";
    case UiTheme::Lilac: return "Lilac";
    case UiTheme::Ocean: return "Ocean";
    case UiTheme::Graphite: return "Graphite";
    case UiTheme::Mint: return "Mint";
    default: return "Sky";
    }
}

constexpr std::uint32_t kSupportedBaudrates[] = {
    9600U,
    115200U,
    230400U,
    460800U,
    921600U,
    1000000U,
    2000000U,
};

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_CONFIG_HPP */
