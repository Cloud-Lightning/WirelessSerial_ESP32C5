#include "AppSettings.hpp"
#include "AppContext.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>

extern "C" {
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
}

namespace wireless_serial {

namespace {

constexpr const char *kNamespace = "ws_app";

void ensureNvsReady()
{
    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        static_cast<void>(nvs_flash_erase());
        err = nvs_flash_init();
    }
    (void)err;
}

std::uint8_t clampPercent(std::uint32_t value, std::uint8_t fallback, bool allowZero)
{
    if (value == 0U) {
        return allowZero ? 0U : 1U;
    }
    if (value <= 100U) {
        return static_cast<std::uint8_t>(value);
    }
    return fallback;
}

bool loadIp(nvs_handle_t handle, const char *key, std::uint8_t (&ip)[4])
{
    std::size_t size = 4U;
    return nvs_get_blob(handle, key, ip, &size) == ESP_OK && size == 4U;
}

void saveIp(nvs_handle_t handle, const char *key, const std::uint8_t (&ip)[4])
{
    nvs_set_blob(handle, key, ip, 4U);
}

void copyCString(char *dst, std::size_t dstSize, const char *src)
{
    if ((dst == nullptr) || (dstSize == 0U) || (src == nullptr)) {
        return;
    }
    std::snprintf(dst, dstSize, "%s", src);
}

void loadString(nvs_handle_t handle, const char *key, char *dst, std::size_t dstSize)
{
    if ((dst == nullptr) || (dstSize == 0U)) {
        return;
    }
    std::size_t size = dstSize;
    if (nvs_get_str(handle, key, dst, &size) != ESP_OK) {
        return;
    }
    dst[dstSize - 1U] = '\0';
}

} // namespace

const char *dataModeName(DataOutputMode mode)
{
    switch (mode) {
    case DataOutputMode::Raw:
        return "RAW";
    case DataOutputMode::A55a:
        return "A55A";
    case DataOutputMode::TextToA55a:
        return "TXT_A55A";
    case DataOutputMode::FixedBinToA55a:
        return "BIN_A55A";
    case DataOutputMode::AutoDetect:
    default:
        return "AUTO";
    }
}

const char *uartChannelName(UartBridgeChannel channel)
{
    switch (channel) {
    case UartBridgeChannel::Uart1:
        return "TX1/RX1";
    case UartBridgeChannel::Uart0:
        return "TX0/RX0";
    case UartBridgeChannel::Both:
    default:
        return "BOTH";
    }
}

std::uint32_t nextBaudrate(std::uint32_t current, int direction)
{
    constexpr std::size_t count = sizeof(kSupportedBaudrates) / sizeof(kSupportedBaudrates[0]);
    int index = 0;
    for (std::size_t i = 0; i < count; ++i) {
        if (kSupportedBaudrates[i] == current) {
            index = static_cast<int>(i);
            break;
        }
    }
    index += (direction >= 0) ? 1 : -1;
    if (index < 0) {
        index = static_cast<int>(count) - 1;
    }
    if (index >= static_cast<int>(count)) {
        index = 0;
    }
    return kSupportedBaudrates[index];
}

void formatIp(const std::uint8_t (&ip)[4], char *buffer, std::size_t size)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    std::snprintf(buffer,
                  size,
                  "%u.%u.%u.%u",
                  static_cast<unsigned>(ip[0]),
                  static_cast<unsigned>(ip[1]),
                  static_cast<unsigned>(ip[2]),
                  static_cast<unsigned>(ip[3]));
}

void copyDefaultIp(std::uint8_t (&dst)[4], const std::uint8_t (&src)[4])
{
    std::memcpy(dst, src, 4U);
}

bool loadAppSettings(AppSettings &settings)
{
    ensureNvsReady();
    nvs_handle_t handle = 0;
    if (nvs_open(kNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    std::uint8_t value8 = 0U;
    std::uint32_t value32 = 0U;
    if (nvs_get_u8(handle, "band", &value8) == ESP_OK) {
        settings.wifiBand = (value8 == static_cast<std::uint8_t>(WifiBand::Ghz2)) ? WifiBand::Ghz2 : WifiBand::Ghz5;
    }
    if (nvs_get_u8(handle, "wifi_mode", &value8) == ESP_OK) {
        settings.wifiMode = (value8 <= static_cast<std::uint8_t>(WifiMode::Off)) ? static_cast<WifiMode>(value8) : WifiMode::ApSta;
    }
    if (nvs_get_u32(handle, "baud", &value32) == ESP_OK) {
        settings.uartBaud = value32;
    }
    if (nvs_get_u8(handle, "uart_ch", &value8) == ESP_OK) {
        settings.uartChannel = (value8 <= static_cast<std::uint8_t>(UartBridgeChannel::Both))
                                   ? static_cast<UartBridgeChannel>(value8)
                                   : UartBridgeChannel::Uart1;
    }
    if (nvs_get_u8(handle, "mode", &value8) == ESP_OK) {
        settings.dataMode = (value8 <= static_cast<std::uint8_t>(DataOutputMode::FixedBinToA55a))
                                ? static_cast<DataOutputMode>(value8)
                                : DataOutputMode::AutoDetect;
    }
    if (nvs_get_u8(handle, "can_fd", &value8) == ESP_OK) {
        settings.canFdEnabled = value8 != 0U;
    }
    if (nvs_get_u8(handle, "can_brs", &value8) == ESP_OK) {
        settings.canBitrateSwitch = value8 != 0U;
    }
    if (nvs_get_u32(handle, "can_nom", &value32) == ESP_OK) {
        settings.canNominalBitrate = value32;
    }
    if (nvs_get_u32(handle, "can_data", &value32) == ESP_OK) {
        settings.canDataBitrate = value32;
    }
    if (nvs_get_u8(handle, "can_flt", &value8) == ESP_OK) {
        settings.canFilterEnabled = value8 != 0U;
    }
    if (nvs_get_u8(handle, "can_fltext", &value8) == ESP_OK) {
        settings.canFilterExt = value8 != 0U;
    }
    if (nvs_get_u32(handle, "can_flts", &value32) == ESP_OK) {
        settings.canFilterStart = value32;
    }
    if (nvs_get_u32(handle, "can_flte", &value32) == ESP_OK) {
        settings.canFilterEnd = value32;
    }
    if (nvs_get_u32(handle, "udp_lport", &value32) == ESP_OK && value32 > 0U && value32 <= 65535U) {
        settings.udpLocalPort = static_cast<std::uint16_t>(value32);
    }
    if (nvs_get_u32(handle, "udp_rport", &value32) == ESP_OK && value32 > 0U && value32 <= 65535U) {
        settings.udpRemotePort = static_cast<std::uint16_t>(value32);
    }
    if (nvs_get_u32(handle, "udp_can", &value32) == ESP_OK && value32 > 0U && value32 <= 65535U) {
        settings.udpCanPort = static_cast<std::uint16_t>(value32);
    }
    if (nvs_get_u32(handle, "udp_mir", &value32) == ESP_OK && value32 > 0U && value32 <= 65535U) {
        settings.udpRawMirrorPort = static_cast<std::uint16_t>(value32);
    }
    if (nvs_get_u8(handle, "raw_mir", &value8) == ESP_OK) {
        settings.rawMirrorEnabled = value8 != 0U;
    }
    if (nvs_get_u8(handle, "strict_d", &value8) == ESP_OK) {
        settings.strictPureData = value8 != 0U;
    }
    {
        UartFrameConfig::Record record{};
        std::size_t size = record.size();
        if (nvs_get_blob(handle, "uart_frame", record.data(), &size) == ESP_OK && size == record.size()) {
            settings.uartFrame.decode(record);
        }
    }
    if (nvs_get_u8(handle, "can_lonly", &value8) == ESP_OK) {
        settings.canListenOnly = value8 != 0U;
    }
    if (nvs_get_u8(handle, "can_bin", &value8) == ESP_OK) {
        settings.canBinaryStream = value8 != 0U;
    }
    if (nvs_get_u8(handle, "fx_len", &value8) == ESP_OK && value8 >= 1U && value8 <= 64U) {
        settings.fixedFrameLen = value8;
    }
    if (nvs_get_u8(handle, "fx_type", &value8) == ESP_OK && value8 <= 6U) {
        settings.fixedSampleType = value8;
    }
    if (nvs_get_u8(handle, "fx_ch", &value8) == ESP_OK && value8 >= 1U && value8 <= 32U) {
        settings.fixedChannels = value8;
    }
    if (nvs_get_u8(handle, "fx_be", &value8) == ESP_OK) {
        settings.fixedBigEndian = value8 != 0U;
    }
    if (nvs_get_u8(handle, "fx_slen", &value8) == ESP_OK && value8 <= 4U) {
        settings.fixedSyncLen = value8;
    }
    {
        std::size_t syncSize = sizeof(settings.fixedSyncBytes);
        static_cast<void>(nvs_get_blob(handle, "fx_sync", settings.fixedSyncBytes, &syncSize));
    }
    if (nvs_get_u8(handle, "fx_tlen", &value8) == ESP_OK && value8 <= 4U) {
        settings.fixedTailLen = value8;
    }
    {
        std::size_t tailSize = sizeof(settings.fixedTailBytes);
        static_cast<void>(nvs_get_blob(handle, "fx_tail", settings.fixedTailBytes, &tailSize));
    }
    if (nvs_get_u8(handle, "bright", &value8) == ESP_OK) {
        settings.brightness = clampPercent(value8, 100U, false);
    }
    if (nvs_get_u8(handle, "anim", &value8) == ESP_OK) {
        settings.animation = clampPercent(value8, 75U, true);
    }
    if (nvs_get_u8(handle, "idle_sec", &value8) == ESP_OK && value8 <= 120U) {
        settings.idleTimeoutSec = value8;
    }
    if (nvs_get_u8(handle, "ui_theme", &value8) == ESP_OK && value8 < kUiThemeCount) {
        settings.theme = static_cast<UiTheme>(value8);
        settings.lightTheme = !isDarkTheme(settings.theme);
    } else if (nvs_get_u8(handle, "light_ui", &value8) == ESP_OK) {
        settings.lightTheme = value8 != 0U;
        settings.theme = settings.lightTheme ? UiTheme::Sky : UiTheme::Ocean;
    } else {
        settings.theme = UiTheme::Sky;
        settings.lightTheme = true;
    }
    if (nvs_get_u8(handle, "boot_media", &value8) == ESP_OK) {
        settings.bootMediaEnabled = value8 != 0U;
    }
    if (nvs_get_u8(handle, "media_src", &value8) == ESP_OK) {
        settings.mediaSource = (value8 <= 3U) ? value8 : 0U;
    }
    if (nvs_get_u8(handle, "boot_src", &value8) == ESP_OK) {
        settings.bootMediaSource = (value8 <= 3U) ? value8 : 0U;
    }
    if (nvs_get_u8(handle, "page", &value8) == ESP_OK) {
        settings.page = sanitizeRestorablePage(value8);
    }
    if (nvs_get_u8(handle, "ph_en", &value8) == ESP_OK) {
        settings.phoneMirrorEnabled = value8 != 0U;
    }
    loadIp(handle, "ph_ip", settings.phoneMirrorIp);
    for (std::size_t i = 0U; i < kMaxWifiPresets; ++i) {
        char key[8]{};
        std::snprintf(key, sizeof(key), "wp_%u", static_cast<unsigned>(i));
        WifiPreset preset{};
        std::size_t presetSize = sizeof(preset);
        if (nvs_get_blob(handle, key, &preset, &presetSize) == ESP_OK && presetSize == sizeof(preset) && preset.used && preset.ssid[0] != '\0') {
            preset.ssid[sizeof(preset.ssid) - 1U] = '\0';
            preset.password[sizeof(preset.password) - 1U] = '\0';
            settings.wifiPresets[i] = preset;
        }
    }
    loadString(handle, "wifi_ssid", settings.wifiSsid, sizeof(settings.wifiSsid));
    std::size_t passLen = sizeof(settings.wifiPassword);
    const esp_err_t hasWifiPass = nvs_get_str(handle, "wifi_pass", settings.wifiPassword, &passLen);
    if (hasWifiPass != ESP_OK) {
        settings.wifiPassword[0] = '\0';
    }
    loadString(handle, "ap_ssid", settings.apSsid, sizeof(settings.apSsid));
    loadString(handle, "view_gif", settings.viewMediaGifFile, sizeof(settings.viewMediaGifFile));
    loadString(handle, "view_bmp", settings.viewMediaBmpFile, sizeof(settings.viewMediaBmpFile));
    loadString(handle, "media_gif", settings.mediaGifFile, sizeof(settings.mediaGifFile));
    loadString(handle, "media_bmp", settings.mediaBmpFile, sizeof(settings.mediaBmpFile));
    loadString(handle, "boot_gif", settings.bootMediaGifFile, sizeof(settings.bootMediaGifFile));
    loadString(handle, "boot_bmp", settings.bootMediaBmpFile, sizeof(settings.bootMediaBmpFile));
    if (settings.wifiSsid[0] == '\0') {
        copyCString(settings.wifiSsid, sizeof(settings.wifiSsid), kWifiSsid);
    }
    if (hasWifiPass != ESP_OK && settings.wifiPassword[0] == '\0') {
        copyCString(settings.wifiPassword, sizeof(settings.wifiPassword), kWifiPassword);
    }
    if (settings.apSsid[0] == '\0') {
        copyCString(settings.apSsid, sizeof(settings.apSsid), "WirelessSerial");
    }
    if (settings.mediaGifFile[0] == '\0') {
        copyCString(settings.mediaGifFile, sizeof(settings.mediaGifFile), "zio.wsa");
    }
    if (settings.mediaBmpFile[0] == '\0') {
        copyCString(settings.mediaBmpFile, sizeof(settings.mediaBmpFile), "zio.bmp");
    }
    if (settings.viewMediaGifFile[0] == '\0') {
        copyCString(settings.viewMediaGifFile, sizeof(settings.viewMediaGifFile), settings.mediaGifFile);
    }
    if (settings.viewMediaBmpFile[0] == '\0') {
        copyCString(settings.viewMediaBmpFile, sizeof(settings.viewMediaBmpFile), settings.mediaBmpFile);
    }
    if (settings.bootMediaGifFile[0] == '\0') {
        copyCString(settings.bootMediaGifFile, sizeof(settings.bootMediaGifFile), settings.mediaGifFile);
    }
    if (settings.bootMediaBmpFile[0] == '\0') {
        copyCString(settings.bootMediaBmpFile, sizeof(settings.bootMediaBmpFile), settings.mediaBmpFile);
    }
    settings.canBitrateSwitch = settings.canFdEnabled && settings.canBitrateSwitch;
    const std::uint32_t maxFilterId = settings.canFilterExt ? 0x1FFFFFFFU : 0x7FFU;
    if (settings.canFilterStart > maxFilterId) {
        settings.canFilterStart = maxFilterId;
    }
    if (settings.canFilterEnd > maxFilterId) {
        settings.canFilterEnd = maxFilterId;
    }
    if (settings.canFilterStart > settings.canFilterEnd) {
        std::swap(settings.canFilterStart, settings.canFilterEnd);
    }
    static_cast<void>(loadIp(handle, "udp_ip", settings.udpRemoteIp));
    static_cast<void>(loadIp(handle, "ap_ip", settings.apIp));
    nvs_close(handle);
    return true;
}

namespace {
std::atomic<bool> g_saveDirty{false};
std::atomic<std::int64_t> g_saveRequestedUs{0};
} // namespace

bool saveAppSettings(const AppSettings &settings)
{
    ensureNvsReady();
    nvs_handle_t handle = 0;
    const esp_err_t openErr = nvs_open(kNamespace, NVS_READWRITE, &handle);
    if (openErr != ESP_OK) {
        ESP_LOGW(kTag, "settings nvs open failed: %s", esp_err_to_name(openErr));
        return false;
    }
    esp_err_t err = ESP_OK;
    auto check = [&](esp_err_t op) {
        if (err == ESP_OK && op != ESP_OK) {
            err = op;
        }
    };
    check(nvs_set_u8(handle, "band", static_cast<std::uint8_t>(settings.wifiBand)));
    check(nvs_set_u8(handle, "wifi_mode", static_cast<std::uint8_t>(settings.wifiMode)));
    check(nvs_set_u32(handle, "baud", settings.uartBaud));
    check(nvs_set_u8(handle, "uart_ch", static_cast<std::uint8_t>(settings.uartChannel)));
    check(nvs_set_u8(handle, "mode", static_cast<std::uint8_t>(settings.dataMode)));
    check(nvs_set_u8(handle, "can_fd", settings.canFdEnabled ? 1U : 0U));
    check(nvs_set_u8(handle, "can_brs", (settings.canFdEnabled && settings.canBitrateSwitch) ? 1U : 0U));
    check(nvs_set_u32(handle, "can_nom", settings.canNominalBitrate));
    check(nvs_set_u32(handle, "can_data", settings.canDataBitrate));
    check(nvs_set_u32(handle, "udp_lport", settings.udpLocalPort));
    check(nvs_set_u32(handle, "udp_rport", settings.udpRemotePort));
    check(nvs_set_u32(handle, "udp_can", settings.udpCanPort));
    check(nvs_set_u32(handle, "udp_mir", settings.udpRawMirrorPort));
    check(nvs_set_u8(handle, "raw_mir", settings.rawMirrorEnabled ? 1U : 0U));
    check(nvs_set_u8(handle, "strict_d", settings.strictPureData ? 1U : 0U));
    const auto uartFrame = settings.uartFrame.encode();
    check(nvs_set_blob(handle, "uart_frame", uartFrame.data(), uartFrame.size()));
    check(nvs_set_u8(handle, "can_lonly", settings.canListenOnly ? 1U : 0U));
    check(nvs_set_u8(handle, "can_bin", settings.canBinaryStream ? 1U : 0U));
    check(nvs_set_u8(handle, "can_flt", settings.canFilterEnabled ? 1U : 0U));
    check(nvs_set_u8(handle, "can_fltext", settings.canFilterExt ? 1U : 0U));
    check(nvs_set_u32(handle, "can_flts", settings.canFilterStart));
    check(nvs_set_u32(handle, "can_flte", settings.canFilterEnd));
    check(nvs_set_u8(handle, "fx_len", settings.fixedFrameLen));
    check(nvs_set_u8(handle, "fx_type", settings.fixedSampleType));
    check(nvs_set_u8(handle, "fx_ch", settings.fixedChannels));
    check(nvs_set_u8(handle, "fx_be", settings.fixedBigEndian ? 1U : 0U));
    check(nvs_set_u8(handle, "fx_slen", settings.fixedSyncLen));
    check(nvs_set_blob(handle, "fx_sync", settings.fixedSyncBytes, sizeof(settings.fixedSyncBytes)));
    check(nvs_set_u8(handle, "fx_tlen", settings.fixedTailLen));
    check(nvs_set_blob(handle, "fx_tail", settings.fixedTailBytes, sizeof(settings.fixedTailBytes)));
    check(nvs_set_u8(handle, "bright", settings.brightness));
    check(nvs_set_u8(handle, "anim", settings.animation));
    check(nvs_set_u8(handle, "idle_sec", settings.idleTimeoutSec));
    check(nvs_set_u8(handle, "ui_theme", static_cast<std::uint8_t>(settings.theme)));
    check(nvs_set_u8(handle, "light_ui", isDarkTheme(settings.theme) ? 0U : 1U));
    check(nvs_set_u8(handle, "boot_media", settings.bootMediaEnabled ? 1U : 0U));
    check(nvs_set_u8(handle, "media_src", settings.mediaSource));
    check(nvs_set_u8(handle, "boot_src", settings.bootMediaSource));
    check(nvs_set_u8(handle, "page", static_cast<std::uint8_t>(settings.page)));
    check(nvs_set_str(handle, "wifi_ssid", settings.wifiSsid));
    check(nvs_set_str(handle, "wifi_pass", settings.wifiPassword));
    check(nvs_set_str(handle, "ap_ssid", settings.apSsid));
    check(nvs_set_str(handle, "view_gif", settings.viewMediaGifFile));
    check(nvs_set_str(handle, "view_bmp", settings.viewMediaBmpFile));
    check(nvs_set_str(handle, "media_gif", settings.mediaGifFile));
    check(nvs_set_str(handle, "media_bmp", settings.mediaBmpFile));
    check(nvs_set_str(handle, "boot_gif", settings.bootMediaGifFile));
    check(nvs_set_str(handle, "boot_bmp", settings.bootMediaBmpFile));
    saveIp(handle, "udp_ip", settings.udpRemoteIp);
    saveIp(handle, "ap_ip", settings.apIp);
    check(nvs_set_u8(handle, "ph_en", settings.phoneMirrorEnabled ? 1U : 0U));
    saveIp(handle, "ph_ip", settings.phoneMirrorIp);
    for (std::size_t i = 0U; i < kMaxWifiPresets; ++i) {
        char key[8]{};
        std::snprintf(key, sizeof(key), "wp_%u", static_cast<unsigned>(i));
        check(nvs_set_blob(handle, key, &settings.wifiPresets[i], sizeof(settings.wifiPresets[i])));
    }
    check(nvs_commit(handle));
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "settings nvs save failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

void requestSaveAppSettings()
{
    g_saveRequestedUs.store(esp_timer_get_time(), std::memory_order_relaxed);
    g_saveDirty.store(true, std::memory_order_release);
}

void flushPendingSettingsSave(bool force)
{
    if (!g_saveDirty.load(std::memory_order_acquire)) {
        return;
    }
    if (!force && (esp_timer_get_time() - g_saveRequestedUs.load(std::memory_order_relaxed) < 400000LL)) {
        return;
    }
    if (g_saveDirty.exchange(false, std::memory_order_acq_rel)) {
        const AppSettings snapshot = copyAppState().settings;
        static_cast<void>(saveAppSettings(snapshot));
    }
}

bool parseUiTheme(const char *text, UiTheme &out)
{
    if (text == nullptr || text[0] == '\0') {
        return false;
    }
    for (std::uint8_t i = 0U; i < kUiThemeCount; ++i) {
        const UiTheme candidate = static_cast<UiTheme>(i);
        if (strcasecmp(text, themeName(candidate)) == 0) {
            out = candidate;
            return true;
        }
    }
    char *end = nullptr;
    const long num = std::strtol(text, &end, 10);
    if (end != text && *end == '\0' && num >= 0 && num < static_cast<long>(kUiThemeCount)) {
        out = static_cast<UiTheme>(num);
        return true;
    }
    return false;
}

} // namespace wireless_serial
