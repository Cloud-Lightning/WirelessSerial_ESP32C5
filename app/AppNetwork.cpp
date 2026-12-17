#include "AppNetwork.hpp"

#include "AppBridge.hpp"
#include "AppUi.hpp"
#include "AppWebConfig.hpp"
#include "AppContext.hpp"
#include "UdpCommandRouter.hpp"
#ifdef C5_DIAGNOSTICS
#include "Bench.hpp"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <new>

extern "C" {
#include "esp_event.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
}

namespace wireless_serial {

namespace {
std::atomic<std::uint32_t> udpGeneration{};
}

const char *bandName(WifiBand band)
{
    return (band == WifiBand::Ghz5) ? "5G" : "2.4G";
}

bool initUdpBridge()
{
    ++udpGeneration;
    if (g_networkSwitching) {
        return false;
    }
    char remoteIp[16]{};
    const AppSettings settings = copyAppState().settings;
    formatIp(settings.udpRemoteIp, remoteIp, sizeof(remoteIp));
    const auto status = g_udp.open(settings.udpLocalPort, settings.udpRemotePort, remoteIp, true);
    if (status != Status::Ok) {
        ESP_LOGE(kTag, "udp init failed status=%d", static_cast<int>(status));
        return false;
    }
    return true;
}

namespace {
struct RawChunk {
    std::uint32_t generation;
    std::uint16_t length;
    std::int64_t enqueuedUs;
    std::uint8_t data[256];
};
QueueHandle_t rawQueue = nullptr;
std::atomic<std::uint32_t> rawErrors{};
std::atomic<std::uint32_t> queueDrops{}, sendRetries{};
std::atomic<std::uint32_t> queueHighWater{}, oldestAgeMs{}, lastSendUs{}, maxSendUs{}, sendFailures{};

void updateMax(std::atomic<std::uint32_t> &target, std::uint32_t value)
{
    std::uint32_t cur = target.load(std::memory_order_relaxed);
    while (value > cur && !target.compare_exchange_weak(cur, value, std::memory_order_relaxed)) {
    }
}

bool sendDatagram(ByteView data, std::uint32_t generation)
{
    if (data.empty() || g_networkSwitching || g_mediaUploadActive || !g_udpLock ||
        xSemaphoreTake(g_udpLock, pdMS_TO_TICKS(8)) != pdTRUE) {
        return false;
    }
    std::array<std::uint8_t, 4> phoneIp{};
    std::uint16_t phonePort = 0;
    withAppState([&](const AppState &state) {
        const auto &settings = state.settings;
        if (settings.phoneMirrorEnabled && settings.phoneMirrorIp[0] != 0U &&
            std::memcmp(settings.phoneMirrorIp, settings.udpRemoteIp, 4U) != 0) {
            std::copy_n(settings.phoneMirrorIp, 4U, phoneIp.begin());
            phonePort = settings.udpRemotePort;
        }
    });
    const bool ok = !g_networkSwitching && generation == udpGeneration && g_udp.isOpen() &&
                    g_udp.write(data) == Status::Ok;
    if (ok && phonePort) {
        static_cast<void>(g_udp.writeTo(data, phoneIp, phonePort));
    }
    xSemaphoreGive(g_udpLock);
    return ok;
}

void rawForwardTask(void *)
{
    RawChunk chunk{};
    std::uint8_t packet[1024];
    for (;;) {
        if (!xQueueReceive(rawQueue, &chunk, portMAX_DELAY)) continue;
        const auto generation = chunk.generation;
        if (generation != udpGeneration) {
            ++queueDrops;
            continue;
        }
        const std::int64_t oldestUs = chunk.enqueuedUs;
        std::size_t used = 0;
        do {
            std::memcpy(packet + used, chunk.data, chunk.length);
            used += chunk.length;
        } while (sizeof(packet) - used >= sizeof(chunk.data) &&
                 xQueuePeek(rawQueue, &chunk, pdMS_TO_TICKS(2)) && chunk.generation == generation &&
                 xQueueReceive(rawQueue, &chunk, 0));
        const std::int64_t nowUs = esp_timer_get_time();
        if (oldestUs > 0 && nowUs > oldestUs) {
            updateMax(oldestAgeMs, static_cast<std::uint32_t>((nowUs - oldestUs) / 1000LL));
        }
        const ByteView data(packet, used);
        const TickType_t start = xTaskGetTickCount();
        const std::int64_t sendStartUs = esp_timer_get_time();
        while (!sendDatagram(data, generation)) {
            if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(1500) ||
                g_networkSwitching || g_mediaUploadActive || generation != udpGeneration || !g_udp.isOpen()) {
                ++rawErrors;
                ++sendFailures;
                break;
            }
            ++sendRetries;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        const std::int64_t sendElapsed = esp_timer_get_time() - sendStartUs;
        if (sendElapsed >= 0) {
            const auto elapsedUs = static_cast<std::uint32_t>(sendElapsed);
            lastSendUs.store(elapsedUs, std::memory_order_relaxed);
            updateMax(maxSendUs, elapsedUs);
        }
    }
}
}

bool startRawForwarder()
{
    static StaticQueue_t control;
    // 1.7 s of full UART blocks at 3 Mbaud. Only the payload queue uses PSRAM.
    constexpr unsigned depth = 2048;
    auto *storage = static_cast<std::uint8_t *>(heap_caps_malloc(
        depth * sizeof(RawChunk), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!storage) return false;
    rawQueue = xQueueCreateStatic(depth, sizeof(RawChunk), storage, &control);
    if (!rawQueue || xTaskCreate(rawForwardTask, "udp_raw", 6144, nullptr, 6, nullptr) != pdPASS) {
        if (rawQueue) vQueueDelete(rawQueue);
        rawQueue = nullptr;
        heap_caps_free(storage);
        return false;
    }
    return true;
}

std::uint32_t rawForwardErrors()
{
    return rawErrors.load() + queueDrops.load();
}

std::uint32_t rawQueueDrops() { return queueDrops.load(); }
std::uint32_t rawSendRetries() { return sendRetries.load(); }
std::uint32_t rawQueueHighWater() { return queueHighWater.load(std::memory_order_relaxed); }
std::uint32_t rawOldestAgeMs() { return oldestAgeMs.load(std::memory_order_relaxed); }
std::uint32_t rawLastSendUs() { return lastSendUs.load(std::memory_order_relaxed); }
std::uint32_t rawMaxSendUs() { return maxSendUs.load(std::memory_order_relaxed); }
std::uint32_t rawSendFailures() { return sendFailures.load(std::memory_order_relaxed); }

void flushRawQueue()
{
    udpGeneration.fetch_add(1U, std::memory_order_acq_rel);
}

void resetRawTelemetry()
{
    queueHighWater.store(0U, std::memory_order_relaxed);
    oldestAgeMs.store(0U, std::memory_order_relaxed);
    lastSendUs.store(0U, std::memory_order_relaxed);
    maxSendUs.store(0U, std::memory_order_relaxed);
    sendFailures.store(0U, std::memory_order_relaxed);
}

bool queueRawBytes(ByteView data)
{
    RawChunk chunk{};
    if (data.empty() || data.size() > sizeof(chunk.data)) return false;
    chunk.generation = udpGeneration.load();
    chunk.enqueuedUs = esp_timer_get_time();
    if (rawQueue) {
        chunk.length = static_cast<std::uint16_t>(data.size());
        std::memcpy(chunk.data, data.data(), data.size());
        if (xQueueSend(rawQueue, &chunk, 0) == pdPASS) {
            updateMax(queueHighWater, static_cast<std::uint32_t>(uxQueueMessagesWaiting(rawQueue)));
            return true;
        }
        ++queueDrops;
        return false;
    }
    const bool ok = sendDatagram(data, chunk.generation);
    if (!ok) {
        ++rawErrors;
        ++sendFailures;
    }
    return ok;
}

void udpSendBytes(ByteView data)
{
    sendDatagram(data, udpGeneration.load());
}

bool udpSendBytesToPort(ByteView data, std::uint16_t remotePort)
{
    if (data.empty() || remotePort == 0U || g_networkSwitching || g_mediaUploadActive || !g_udpLock ||
        xSemaphoreTake(g_udpLock, pdMS_TO_TICKS(8)) != pdTRUE) {
        return false;
    }
    std::array<std::uint8_t, 4> ip{};
    std::array<std::uint8_t, 4> phoneIp{};
    bool phoneMirror = false;
    withAppState([&](const AppState &state) {
        std::copy_n(state.settings.udpRemoteIp, 4U, ip.begin());
        std::copy_n(state.settings.phoneMirrorIp, 4U, phoneIp.begin());
        phoneMirror = state.settings.phoneMirrorEnabled;
    });
    const bool ok = !g_networkSwitching && g_udp.isOpen() && g_udp.writeTo(data, ip, remotePort) == Status::Ok;
    if (ok && phoneMirror && phoneIp[0] != 0U && phoneIp != ip) {
        static_cast<void>(g_udp.writeTo(data, phoneIp, remotePort));
    }
    xSemaphoreGive(g_udpLock);
    return ok;
}

void udpSendText(const char *text)
{
    if (text) udpSendBytes(ByteView(reinterpret_cast<const std::uint8_t *>(text), std::strlen(text)));
}

namespace {

constexpr std::uint32_t kWifiWatchIntervalMs = 15000U;
constexpr std::uint32_t kWifiWatchConnectTimeoutMs = 8000U;

void wifiEventHandler(void *, esp_event_base_t eventBase, std::int32_t eventId, void *eventData)
{
    if (eventBase != WIFI_EVENT) {
        return;
    }
    if (eventId == WIFI_EVENT_AP_STACONNECTED) {
        withAppState([](AppState &state) { state.apClients += 1; });
    } else if (eventId == WIFI_EVENT_AP_STADISCONNECTED) {
        withAppState([](AppState &state) {
            if (state.apClients > 0) {
                state.apClients -= 1;
            }
        });
    } else if (eventId == WIFI_EVENT_AP_START || eventId == WIFI_EVENT_STA_START) {
        static_cast<void>(esp_wifi_set_max_tx_power(48)); // 12 dBm
        markBootNetworkReady();
    } else {
        static_cast<void>(eventData);
    }
}

void handleUdpCommand(const char *data, int length)
{
    if (data == nullptr || length <= 0) {
        return;
    }

    struct EspUdpActions {
        static bool sendUart(const std::uint8_t *payload, std::size_t size)
        {
            return sendUartCommand(payload, size);
        }

        static bool sendCan(const wireless_serial::CanCommandFrame &parsed, int *statusCode)
        {
            CanFrame can{};
            can.id = parsed.id;
            can.dlc = parsed.dlc;
            can.data = parsed.data;
            can.extendedId = parsed.extendedId;
            can.fdFrame = parsed.fdFrame;
            can.bitrateSwitch = parsed.bitrateSwitch;
            can.remoteFrame = parsed.remoteFrame;
            Status canStatus = Status::Error;
            const bool ok = sendCanCommand(can, &canStatus);
            if (statusCode != nullptr) {
                *statusCode = static_cast<int>(canStatus);
            }
            return ok;
        }

        static void sendUdpText(const char *text)
        {
            udpSendText(text);
        }

        static void setWifiBand2G()
        {
            static_cast<void>(startWifiAp(WifiBand::Ghz2));
        }

        static void setWifiBand5G()
        {
            static_cast<void>(startWifiAp(WifiBand::Ghz5));
        }
    };

    bool strict = false, fd = false, brs = false;
    withAppState([&](const AppState &state) {
        strict = state.settings.strictPureData;
        fd = state.settings.canFdEnabled;
        brs = state.settings.canBitrateSwitch;
    });
    if (strict) {
        static_cast<void>(sendUartCommand(reinterpret_cast<const std::uint8_t *>(data), static_cast<std::size_t>(length)));
        return;
    }
    wireless_serial::routeUdpPacket(reinterpret_cast<const std::uint8_t *>(data),
                                    static_cast<std::size_t>(length),
                                    fd, brs,
                                    EspUdpActions{});
}

} // namespace

esp_err_t startWifiAp(WifiBand band)
{
    static bool initialized = false;
    if (!initialized) {
        if (g_nvs.init() != Status::Ok || g_wifi.init() != Status::Ok) {
            return ESP_FAIL;
        }
        ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiEventHandler, nullptr, nullptr));
        initialized = true;
    }

    const auto settings = copyAppState().settings;
    WifiApConfig ap{};
    ap.password = kWifiPassword;
    ap.maxConnections = 4U;
    ap.hidden = false;
    char apSsid[40]{};
    std::snprintf(apSsid,
                  sizeof(apSsid),
                  "%s-%s",
                  settings.apSsid[0] != '\0' ? settings.apSsid : "Rotor-C5",
                  (band == WifiBand::Ghz5) ? "5G" : "2.4G");
    ap.ssid = apSsid;
    ap.channel = (band == WifiBand::Ghz5) ? 36U : 6U;
    ap.prefer5g = (band == WifiBand::Ghz5);
    if (auto *netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF")) {
        esp_netif_ip_info_t info{};
        const auto *ip = settings.apIp;
        info.ip.addr = esp_netif_htonl(esp_netif_ip4_makeu32(ip[0],ip[1],ip[2],ip[3]));
        info.gw = info.ip;
        info.netmask.addr = esp_netif_htonl(0xffffff00U);
        esp_netif_dhcps_stop(netif);
        const auto setIp = esp_netif_set_ip_info(netif, &info);
        esp_netif_dhcps_start(netif);
        if (setIp != ESP_OK) return setIp;
    }

    ESP_LOGI(kTag, "starting AP ssid=%s band=%s ip=%u.%u.%u.%u",
             ap.ssid,
             bandName(band),
             static_cast<unsigned>(settings.apIp[0]),
             static_cast<unsigned>(settings.apIp[1]),
             static_cast<unsigned>(settings.apIp[2]),
             static_cast<unsigned>(settings.apIp[3]));
    auto status = g_wifi.startAp(ap);
    if ((status != Status::Ok) && (band == WifiBand::Ghz5)) {
        ESP_LOGW(kTag, "5G AP start failed status=%d, falling back to 2.4G", static_cast<int>(status));
        static_cast<void>(g_wifi.stop());
        vTaskDelay(pdMS_TO_TICKS(250));
        band = WifiBand::Ghz2;
        std::snprintf(apSsid,
                      sizeof(apSsid),
                      "%s-2.4G",
                      settings.apSsid[0] != '\0' ? settings.apSsid : "Rotor-C5");
        ap.ssid = apSsid;
        ap.channel = 6U;
        ap.prefer5g = false;
        ESP_LOGI(kTag, "starting fallback AP ssid=%s band=%s", ap.ssid, bandName(band));
        status = g_wifi.startAp(ap);
    }

    const bool started = (status == Status::Ok);
    if (started) {
        static_cast<void>(esp_wifi_set_max_tx_power(48));
        markBootNetworkReady();
    }
    withAppState([&](AppState &state) {
        state.band = band;
        state.apStarted = started;
        state.wifiStarted = started || state.staConnected;
        state.apClients = 0;
        if (started && !state.staConnected) {
            formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
        } else if (!state.staConnected) {
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
    });
    if (started) {
        ESP_LOGI(kTag, "AP started ssid=%s band=%s ip=%s", ap.ssid, bandName(band), copyAppState().ip);
        char bootLine[96]{};
        std::snprintf(bootLine,
                      sizeof(bootLine),
                      "status_band:%s,status_udp_port:%u\n",
                      bandName(band),
                      static_cast<unsigned>(copyAppState().settings.udpRemotePort));
        udpSendText(bootLine);
    } else {
        ESP_LOGE(kTag, "AP start failed final band=%s status=%d", bandName(band), static_cast<int>(status));
    }
    return started ? ESP_OK : ((status == Status::Unsupported) ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL);
}

esp_err_t startConfigAp()
{
    return startWifiAp(WifiBand::Ghz2);
}

esp_err_t connectWifiSta()
{
    if (g_nvs.init() != Status::Ok || g_wifi.init() != Status::Ok) {
        return ESP_FAIL;
    }

    WifiStaConfig sta{};
    const auto settings = copyAppState().settings;
    sta.ssid = settings.wifiSsid;
    sta.password = settings.wifiPassword;
    sta.timeoutMs = kWifiConnectTimeoutMs;
    sta.autoReconnect = true;
    const auto requestedBand = settings.wifiBand;
    sta.prefer5g = (requestedBand == WifiBand::Ghz5);
    sta.force5g = false;
    sta.force2g = false;

    const auto status = g_wifi.connectSta(sta);
    const auto wifi = g_wifi.status();
    const bool connected = (status == Status::Ok) && wifi.staConnected;
    withAppState([&](AppState &state) {
        if (connected) {
            state.band = wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
            state.settings.wifiBand = state.band;
        }
        state.staConnected = connected;
        state.wifiStarted = state.apStarted || connected;
        if (connected) {
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
        } else if (state.apStarted) {
            formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
        } else {
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
    });
    saveAppSettings(copyAppState().settings);

    if (connected) {
        ESP_LOGI(kTag, "STA connected ssid=%s ip=%s band=%s channel=%u rssi=%d",
                 settings.wifiSsid,
                 wifi.ip,
                 wifi.band5g ? "5G" : "2.4G",
                 static_cast<unsigned>(wifi.channel),
                 static_cast<int>(wifi.rssi));
        return ESP_OK;
    }

    ESP_LOGE(kTag, "STA connect failed ssid=%s status=%d", settings.wifiSsid, static_cast<int>(status));
    return (status == Status::Unsupported) ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL;
}

esp_err_t connectWifiStaOnly(WifiBand preferredBand)
{
    if (g_nvs.init() != Status::Ok || g_wifi.init() != Status::Ok) {
        return ESP_FAIL;
    }

    WifiStaConfig sta{};
    const auto settings = copyAppState().settings;
    sta.ssid = settings.wifiSsid;
    sta.password = settings.wifiPassword;
    sta.timeoutMs = kWifiConnectTimeoutMs;
    sta.autoReconnect = true;
    sta.prefer5g = (preferredBand == WifiBand::Ghz5);
    sta.force5g = false;
    sta.force2g = false;

    const auto status = g_wifi.connectSta(sta);
    const auto wifi = g_wifi.status();
    const bool connected = (status == Status::Ok) && wifi.staConnected;
    withAppState([&](AppState &state) {
        if (connected) {
            state.band = wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
            state.settings.wifiBand = state.band;
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
        } else {
            state.band = preferredBand;
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
        state.apStarted = false;
        state.staConnected = connected;
        state.wifiStarted = connected;
    });
    saveAppSettings(copyAppState().settings);

    if (connected) {
        ESP_LOGI(kTag, "STA-only connected ssid=%s ip=%s band=%s", settings.wifiSsid, wifi.ip, wifi.band5g ? "5G" : "2.4G");
        return ESP_OK;
    }
    ESP_LOGE(kTag, "STA-only connect failed ssid=%s status=%d", settings.wifiSsid, static_cast<int>(status));
    return (status == Status::Unsupported) ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL;
}

esp_err_t applyWifiMode(WifiMode mode, WifiBand preferredBand)
{
    ESP_LOGI(kTag, "apply WiFi mode=%u band=%s", static_cast<unsigned>(mode), bandName(preferredBand));
    g_networkSwitching = true;
    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    static_cast<void>(g_udp.close());
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }
    static_cast<void>(g_wifi.stop());
    withAppState([&](AppState &state) {
        state.settings.wifiMode = mode;
        state.settings.wifiBand = preferredBand;
        state.band = preferredBand;
        state.apStarted = false;
        state.staConnected = false;
        state.wifiStarted = false;
        state.apClients = 0;
        std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        requestSaveAppSettings();
    });

    if (mode == WifiMode::Off) {
        g_networkSwitching = false;
        return ESP_OK;
    }

    esp_err_t result = ESP_OK;
    if ((mode == WifiMode::Ap) || (mode == WifiMode::ApSta)) {
        result = startWifiAp(preferredBand);
    }
    if ((mode == WifiMode::Sta) || (mode == WifiMode::ApSta)) {
        const esp_err_t staResult = (mode == WifiMode::Sta) ? connectWifiStaOnly(preferredBand) : connectWifiSta();
        if (staResult != ESP_OK) {
            result = staResult;
            if (mode == WifiMode::ApSta && copyAppState().apStarted) {
                result = ESP_OK;
            } else if (mode == WifiMode::Sta) {
                ESP_LOGW(kTag, "STA-only failed, staying in STA mode for diagnostics");
            }
        }
    }
    {
        bool udpOk = false;
        if (g_udpLock != nullptr) {
            xSemaphoreTake(g_udpLock, portMAX_DELAY);
        }
        g_networkSwitching = false;
        udpOk = copyAppState().wifiStarted ? initUdpBridge() : false;
        if (g_udpLock != nullptr) {
            xSemaphoreGive(g_udpLock);
        }
        (void)udpOk;
    }
    g_networkSwitching = false;
    return result;
}

esp_err_t reconnectWifiSta(WifiBand preferredBand)
{
    ESP_LOGI(kTag, "reconnect STA requested band=%s", bandName(preferredBand));
    g_networkSwitching = true;
    vTaskDelay(pdMS_TO_TICKS(250));
    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    static_cast<void>(g_udp.close());
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }
    static_cast<void>(g_wifi.stop());
    withAppState([](AppState &state) {
        state.apStarted = false;
        state.staConnected = false;
        state.wifiStarted = false;
        state.apClients = 0;
        std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
    });

    esp_err_t apStatus = startWifiAp(preferredBand);
    if ((apStatus != ESP_OK) && (preferredBand == WifiBand::Ghz5)) {
        apStatus = startWifiAp(WifiBand::Ghz2);
    }

    WifiStaConfig sta{};
    const auto settings = copyAppState().settings;
    sta.ssid = settings.wifiSsid;
    sta.password = settings.wifiPassword;
    sta.timeoutMs = kWifiConnectTimeoutMs;
    sta.autoReconnect = true;
    sta.prefer5g = (preferredBand == WifiBand::Ghz5);
    sta.force5g = false;
    sta.force2g = false;

    auto status = g_wifi.connectSta(sta);
    if ((status == Status::Unsupported || status == Status::Error || status == Status::Timeout) &&
        preferredBand == WifiBand::Ghz5) {
        ESP_LOGW(kTag, "5G reconnect failed status=%d, fallback to 2.4G", static_cast<int>(status));
        static_cast<void>(startWifiAp(WifiBand::Ghz2));
        sta.prefer5g = false;
        sta.force5g = false;
        sta.force2g = false;
        status = g_wifi.connectSta(sta);
    }

    const auto wifi = g_wifi.status();
    const bool connected = (status == Status::Ok) && wifi.staConnected;
    withAppState([&](AppState &state) {
        state.band = connected ? (wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2) : (state.apStarted ? state.band : preferredBand);
        state.settings.wifiBand = state.band;
        state.staConnected = connected;
        state.wifiStarted = state.apStarted || connected;
        if (connected) {
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
        } else if (state.apStarted) {
            formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
        } else {
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
    });

    if (!connected) {
        ESP_LOGE(kTag, "STA reconnect failed requested=%s status=%d", bandName(preferredBand), static_cast<int>(status));
        if (!copyAppState().apStarted) {
            static_cast<void>(startWifiAp(WifiBand::Ghz2));
        }
        withAppState([](AppState &state) {
            if (!state.staConnected && !state.apStarted) {
                state.band = WifiBand::Ghz2;
                state.settings.wifiBand = WifiBand::Ghz2;
                state.wifiStarted = false;
                std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
            } else if (!state.staConnected && state.apStarted) {
                state.settings.wifiBand = state.band;
                state.wifiStarted = true;
                formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
            }
            requestSaveAppSettings();
        });
        g_networkSwitching = false;
        return (status == Status::Unsupported) ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL;
    }
    saveAppSettings(copyAppState().settings);

    bool udpOk = false;
    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    g_networkSwitching = false;
    udpOk = initUdpBridge();
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }
    ESP_LOGI(kTag,
             "STA reconnected requested=%s actual=%s ip=%s udp=%d",
             bandName(preferredBand),
             wifi.band5g ? "5G" : "2.4G",
             wifi.ip,
             udpOk ? 1 : 0);
    return udpOk ? ESP_OK : ESP_FAIL;
}

void networkReconnectTask(void *param)
{
    const auto band = static_cast<WifiBand>(reinterpret_cast<std::uintptr_t>(param));
    static_cast<void>(reconnectWifiSta(band));
    vTaskDelete(nullptr);
}

struct WifiApplyTaskParam {
    WifiMode mode;
    WifiBand band;
};

void wifiApplyTask(void *param)
{
    auto *apply = static_cast<WifiApplyTaskParam *>(param);
    const WifiMode mode = apply->mode;
    const WifiBand band = apply->band;
    delete apply;
    vTaskDelay(pdMS_TO_TICKS(250));
    static_cast<void>(applyWifiMode(mode, band));
    vTaskDelete(nullptr);
}

bool wifiModeNeedsSta(WifiMode mode)
{
    return (mode == WifiMode::Sta) || (mode == WifiMode::ApSta);
}

esp_err_t tryConnectSavedStaCurrentMode()
{
    const AppState before = copyAppState();
    if (!wifiModeNeedsSta(before.settings.wifiMode) || before.staConnected ||
        before.settings.wifiSsid[0] == '\0') {
        return ESP_OK;
    }

    WifiStaConfig sta{};
    sta.ssid = before.settings.wifiSsid;
    sta.password = before.settings.wifiPassword;
    sta.timeoutMs = kWifiWatchConnectTimeoutMs;
    sta.autoReconnect = false;
    sta.prefer5g = (before.settings.wifiBand == WifiBand::Ghz5);
    sta.force5g = false;
    sta.force2g = false;

    ESP_LOGI(kTag, "STA watch scan/connect ssid=%s mode=%u band=%s",
             before.settings.wifiSsid,
             static_cast<unsigned>(before.settings.wifiMode),
             bandName(before.settings.wifiBand));
    g_networkSwitching = true;
    const auto status = g_wifi.connectSta(sta);
    const auto wifi = g_wifi.status();
    const bool connected = (status == Status::Ok) && wifi.staConnected;

    withAppState([&](AppState &state) {
        state.apStarted = wifi.apEnabled;
        state.staConnected = connected;
        state.wifiStarted = wifi.started || wifi.apEnabled || connected;
        if (connected) {
            state.band = wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
            state.settings.wifiBand = state.band;
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
            requestSaveAppSettings();
        } else if (wifi.apEnabled) {
            formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
        } else {
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
    });

    if (!connected) {
        ESP_LOGW(kTag, "STA watch not connected ssid=%s status=%d", before.settings.wifiSsid, static_cast<int>(status));
        g_networkSwitching = false;
        return (status == Status::Unsupported) ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL;
    }

    bool udpOk = false;
    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    g_networkSwitching = false;
    if (!g_udp.isOpen()) {
        udpOk = initUdpBridge();
    } else {
        udpOk = true;
    }
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }
    ESP_LOGI(kTag,
             "STA watch connected ssid=%s ip=%s band=%s udp=%d",
             before.settings.wifiSsid,
             wifi.ip,
             wifi.band5g ? "5G" : "2.4G",
             udpOk ? 1 : 0);
    return udpOk ? ESP_OK : ESP_FAIL;
}

bool requestWifiModeApply(WifiMode mode, WifiBand preferredBand)
{
    if (g_networkSwitching) {
        return false;
    }
    auto *param = new (std::nothrow) WifiApplyTaskParam{mode, preferredBand};
    if (param == nullptr) {
        return false;
    }
    const BaseType_t created = xTaskCreate(wifiApplyTask, "wifi_apply", 12288, param, 3, nullptr);
    if (created != pdPASS) {
        delete param;
        return false;
    }
    return true;
}

bool requestNetworkReconnect(WifiBand preferredBand)
{
    if (g_networkSwitching) {
        return false;
    }
    return xTaskCreate(networkReconnectTask,
                       "net_reconn",
                       12288,
                       reinterpret_cast<void *>(static_cast<std::uintptr_t>(preferredBand)),
                       3,
                       nullptr) == pdPASS;
}

namespace {

void wifiPresetSwitchTask(void *arg)
{
    const std::uint8_t slot = static_cast<std::uint8_t>(reinterpret_cast<std::uintptr_t>(arg));
    const AppState before = copyAppState();
    char prevSsid[33]{};
    char prevPass[65]{};
    std::snprintf(prevSsid, sizeof(prevSsid), "%s", before.settings.wifiSsid);
    std::snprintf(prevPass, sizeof(prevPass), "%s", before.settings.wifiPassword);

    if (slot >= kMaxWifiPresets || !before.settings.wifiPresets[slot].used ||
        before.settings.wifiPresets[slot].ssid[0] == '\0') {
        withAppState([&](AppState &state) {
            state.wifiPresetSwitching = false;
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "invalid_slot");
        });
        vTaskDelete(nullptr);
        return;
    }

    const WifiPreset target = before.settings.wifiPresets[slot];
    g_networkSwitching = true;
    vTaskDelay(pdMS_TO_TICKS(250));
    withAppState([&](AppState &state) {
        state.wifiPresetSwitching = true;
        std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "switching:%.32s", target.ssid);
    });

    WifiStaConfig sta{};
    sta.ssid = target.ssid;
    sta.password = target.password;
    sta.timeoutMs = 10000U;
    sta.autoReconnect = false;
    sta.prefer5g = (before.settings.wifiBand == WifiBand::Ghz5);

    const auto status = g_wifi.connectSta(sta);
    const auto wifi = g_wifi.status();
    const bool connected = (status == Status::Ok) && wifi.staConnected;

    if (connected) {
        withAppState([&](AppState &state) {
            std::snprintf(state.settings.wifiSsid, sizeof(state.settings.wifiSsid), "%s", target.ssid);
            std::snprintf(state.settings.wifiPassword, sizeof(state.settings.wifiPassword), "%s", target.password);
            state.apStarted = wifi.apEnabled;
            state.staConnected = true;
            state.wifiStarted = true;
            state.band = wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
            state.settings.wifiBand = state.band;
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
            state.wifiPresetSwitching = false;
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "connected:%s", wifi.ip);
            requestSaveAppSettings();
        });
        flushPendingSettingsSave(true);
    } else {
        // Rollback to previous working credentials without overwriting saved default
        WifiStaConfig rollbackSta{};
        rollbackSta.ssid = prevSsid;
        rollbackSta.password = prevPass;
        rollbackSta.timeoutMs = 8000U;
        rollbackSta.autoReconnect = false;
        rollbackSta.prefer5g = (before.settings.wifiBand == WifiBand::Ghz5);
        static_cast<void>(g_wifi.connectSta(rollbackSta));
        const auto rbWifi = g_wifi.status();
        withAppState([&](AppState &state) {
            std::snprintf(state.settings.wifiSsid, sizeof(state.settings.wifiSsid), "%s", prevSsid);
            std::snprintf(state.settings.wifiPassword, sizeof(state.settings.wifiPassword), "%s", prevPass);
            state.apStarted = rbWifi.apEnabled;
            state.staConnected = rbWifi.staConnected;
            state.wifiStarted = rbWifi.started || rbWifi.apEnabled || rbWifi.staConnected;
            if (rbWifi.staConnected) {
                std::snprintf(state.ip, sizeof(state.ip), "%s", rbWifi.ip);
            } else if (rbWifi.apEnabled) {
                formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
            }
            state.wifiPresetSwitching = false;
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "failed_rollback:%.32s", target.ssid);
        });
    }

    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    g_networkSwitching = false;
    static_cast<void>(initUdpBridge());
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }
    vTaskDelete(nullptr);
}

} // namespace

bool requestWifiPresetSwitch(std::uint8_t slot)
{
    if (g_networkSwitching || slot >= kMaxWifiPresets) {
        return false;
    }
    const AppState cur = copyAppState();
    if (cur.wifiPresetSwitching || !cur.settings.wifiPresets[slot].used ||
        cur.settings.wifiPresets[slot].ssid[0] == '\0') {
        return false;
    }
    withAppState([&](AppState &state) {
        state.wifiPresetSwitching = true;
        std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "accepted:%u", static_cast<unsigned>(slot));
    });
    const BaseType_t ok = xTaskCreate(wifiPresetSwitchTask,
                                      "wifi_preset",
                                      12288,
                                      reinterpret_cast<void *>(static_cast<std::uintptr_t>(slot)),
                                      3,
                                      nullptr);
    if (ok != pdPASS) {
        withAppState([&](AppState &state) {
            state.wifiPresetSwitching = false;
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "task_err");
        });
        return false;
    }
    return true;
}

void syncWifiStatusFromDriver()
{
    if (g_networkSwitching) {
        return;
    }

    const auto wifi = g_wifi.status();
    withAppState([&](AppState &state) {
        state.apStarted = wifi.apEnabled;
        state.staConnected = wifi.staConnected;
        state.wifiStarted = wifi.started || wifi.apEnabled || wifi.staConnected;
        if (wifi.staConnected) {
            state.band = wifi.band5g ? WifiBand::Ghz5 : WifiBand::Ghz2;
            state.settings.wifiBand = state.band;
            std::snprintf(state.ip, sizeof(state.ip), "%s", wifi.ip);
        } else if (wifi.apEnabled) {
            formatIp(state.settings.apIp, state.ip, sizeof(state.ip));
        } else {
            std::snprintf(state.ip, sizeof(state.ip), "%s", "0.0.0.0");
        }
    });
}

void wifiWatchTask(void *)
{
    std::uint32_t backoffMs = kWifiWatchIntervalMs;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(backoffMs));
        const AppState state = copyAppState();
        if (state.staConnected) {
            backoffMs = kWifiWatchIntervalMs;
        }
        if (!g_networkSwitching && state.staConnected && !state.otaStarted &&
            g_ota.startWebUpdate(80U) == Status::Ok) {
            const bool configured = initWebConfig();
            withAppState([&](AppState &s) { s.otaStarted = true; });
            ESP_LOGI(kTag, "Web restored config=%u", unsigned(configured));
        }
        if (g_networkSwitching || g_mediaUploadActive || state.staConnected ||
            !wifiModeNeedsSta(state.settings.wifiMode) || state.settings.wifiSsid[0] == '\0') {
            continue;
        }
        static_cast<void>(tryConnectSavedStaCurrentMode());
        if (!copyAppState().staConnected) {
            backoffMs = std::min<std::uint32_t>(backoffMs * 2U, 30000U);
        } else {
            backoffMs = kWifiWatchIntervalMs;
        }
    }
}

void udpRxTask(void *)
{
    // Leave one byte for detecting oversized datagrams before forwarding to UART.
    constexpr std::size_t maxPayload = 1472;
    static std::array<char, maxPayload + 1> buffer{};
    while (true) {
        if (g_networkSwitching || g_mediaUploadActive || !g_udp.isOpen()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        std::size_t received = 0U;
        Status status = Status::Timeout;
        if (!g_udpLock || xSemaphoreTake(g_udpLock, portMAX_DELAY) != pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (!g_networkSwitching && g_udp.isOpen()) {
#ifdef C5_DIAGNOSTICS
            std::array<std::uint8_t, 4> source{};
            std::uint16_t port = 0;
            status = g_udp.readFrom(ByteSpan(reinterpret_cast<std::uint8_t *>(buffer.data()), buffer.size()),
                                    received, source, port, 1U);
            if (status == Status::Ok && received <= maxPayload &&
                benchUdpEcho(buffer.data(), received, source, port)) {
                xSemaphoreGive(g_udpLock);
                continue;
            }
#else
            status = g_udp.read(ByteSpan(reinterpret_cast<std::uint8_t *>(buffer.data()), buffer.size()), received, 1U);
#endif
        }
        xSemaphoreGive(g_udpLock);
        if (received > maxPayload) {
            udpSendText("uart_status:0,uart_error:datagram_too_large\n");
        } else if ((status == Status::Ok) && (received > 0U)) {
            handleUdpCommand(buffer.data(), static_cast<int>(received));
        } else if (status == Status::Error) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (!received) vTaskDelay(1);
    }
}

} // namespace wireless_serial
