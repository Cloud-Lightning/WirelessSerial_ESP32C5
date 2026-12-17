#include "AppMain.hpp"

#include "AppBridge.hpp"
#ifdef C5_DIAGNOSTICS
#include "Bench.hpp"
#endif
#include "AppConfig.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"
#include "AppTelemetry.hpp"
#include "AppStorage.hpp"
#include "AppUi.hpp"
#include "AppWebConfig.hpp"

#include <cstdio>

extern "C" {
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/lp_analog_peri_reg.h"
}

namespace {

const char *resetReasonName(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_UNKNOWN:
        return "unknown";
    case ESP_RST_POWERON:
        return "poweron";
    case ESP_RST_EXT:
        return "ext";
    case ESP_RST_SW:
        return "software";
    case ESP_RST_PANIC:
        return "panic";
    case ESP_RST_INT_WDT:
        return "int_wdt";
    case ESP_RST_TASK_WDT:
        return "task_wdt";
    case ESP_RST_WDT:
        return "wdt";
    case ESP_RST_DEEPSLEEP:
        return "deepsleep";
    case ESP_RST_BROWNOUT:
        return "brownout";
    case ESP_RST_SDIO:
        return "sdio";
    case ESP_RST_USB:
        return "usb";
    case ESP_RST_JTAG:
        return "jtag";
    case ESP_RST_PWR_GLITCH:
        return "pwr_glitch";
    default:
        return "other";
    }
}

void networkStartupTask(void *)
{
    using namespace wireless_serial;

    vTaskDelay(pdMS_TO_TICKS(150));
    const AppState initialState = copyAppState();
    // Allocate the HTTP task while a contiguous stack is still available.
    if (initialState.settings.wifiMode != WifiMode::Off && g_wifi.init() == Status::Ok) {
        static_cast<void>(g_ota.startWebUpdate(80U));
    }
    const esp_err_t netStatus = applyWifiMode(initialState.settings.wifiMode, initialState.settings.wifiBand);
    debugUsbWrite((netStatus == ESP_OK) ? "[DBG] WiFi mode ok\r\n" : "[DBG] WiFi mode fail\r\n");
    markBootNetworkReady();
    const auto netState = copyAppState();
    const bool netEnabled = (initialState.settings.wifiMode != WifiMode::Off);
    const bool otaOk = netEnabled && (g_ota.startWebUpdate(80U) == Status::Ok);
    debugUsbWrite(otaOk ? "[DBG] OTA init ok\r\n" : "[DBG] OTA init fail\r\n");
    const bool webConfigOk = otaOk && initWebConfig();
    debugUsbWrite(webConfigOk ? "[DBG] Web config ok\r\n" : "[DBG] Web config fail\r\n");
    withAppState([&](AppState &state) {
        state.otaStarted = otaOk;
    });
    ESP_LOGI(kTag,
             "Wireless UDP serial bridge network: sta=%s baud=%lu ap=%d udp=%d ota=%d web=%d mode=%s wifi=%s",
             initialState.settings.wifiSsid,
             static_cast<unsigned long>(initialState.settings.uartBaud),
             netState.apStarted ? 1 : 0,
             g_udp.isOpen() ? 1 : 0,
             otaOk ? 1 : 0,
             webConfigOk ? 1 : 0,
             dataModeName(initialState.settings.dataMode),
             esp_err_to_name(netStatus));
    debugUsbWrite("[DBG] Network startup task done\r\n");

    udpSendText(kLedSelfTestMode ? "status_boot:1,status_mode:led_selftest\n" : "status_boot:1,status_mode:udp_uart_can\n");
    vTaskDelete(nullptr);
}

void storageStartupTask(void *)
{
    using namespace wireless_serial;

    const bool storageOk = initAssetStorage();
    debugUsbWrite(storageOk ? "[DBG] Storage init ok\r\n" : "[DBG] Storage init fail\r\n");
    requestUiRefresh();
    requestBootMediaPlayback();
    vTaskDelete(nullptr);
}

} // namespace

void AppMain()
{
    using namespace wireless_serial;

    const auto resetReason = esp_reset_reason();
    // Disable ultra-sensitive VDDPST power-glitch reset so WiFi RF calibration transients
    // on USB/5V hot-plug do not cause an infinite bootloop (real BOD LVL7 remains enabled).
    REG_SET_FIELD(LP_ANA_POWER_GLITCH_CNTL_REG, LP_ANA_PWR_GLITCH_RESET_ENA, 0);
    char resetLine[96]{};
    std::snprintf(resetLine,
                  sizeof(resetLine),
                  "[DBG] reset reason=%s (%d)\r\n",
                  resetReasonName(resetReason),
                  static_cast<int>(resetReason));
    debugUsbWrite(resetLine);
    ESP_LOGI(kTag, "reset reason=%s (%d)", resetReasonName(resetReason), static_cast<int>(resetReason));
    ESP_LOGI(kTag, "firmware built %s %s", __DATE__, __TIME__);
    debugUsbWrite("[DBG] AppMain begin\r\n");
    static_cast<void>(g_nvs.init());
    debugUsbWrite("[DBG] NVS init done\r\n");
    initAppState();
    debugUsbWrite("[DBG] AppState init done\r\n");
    initGpio();
    debugUsbWrite("[DBG] GPIO init done\r\n");
    const bool displayOk = initDisplay();
    debugUsbWrite(displayOk ? "[DBG] Display init ok\r\n" : "[DBG] Display init fail\r\n");
    withAppState([&](AppState &state) {
        state.displayStarted = displayOk;
    });
    if (displayOk) {
        xTaskCreate(displayTask, "st7735", 13312, nullptr, 4, nullptr);
    }
    if (kEnableNetworkStartup && kEnableUdpRx) {
        ESP_ERROR_CHECK(xTaskCreate(udpRxTask, "udp_rx", 7168, nullptr, 3, nullptr) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
    }
    xTaskCreate(storageStartupTask, "storage", 4096, nullptr, 5, nullptr);
    if (kEnableNetworkStartup) {
        xTaskCreate(networkStartupTask, "net_start", 16384, nullptr, 3, nullptr);
    } else {
        markBootNetworkReady();
        debugUsbWrite("[DBG] Network startup disabled\r\n");
    }
    const bool uartOk = kEnableUartBridge ? initUartBridge() : false;
    debugUsbWrite(uartOk ? "[DBG] UART bridge ok\r\n" : "[DBG] UART bridge fail\r\n");
    const bool canOk = kEnableCanBridge ? initCanBridge() : false;
    debugUsbWrite(canOk ? "[DBG] CAN bridge ok\r\n" : "[DBG] CAN bridge fail\r\n");

    withAppState([&](AppState &state) {
        state.canStarted = canOk;
    });
    xTaskCreate(buttonTask, "buttons", 4096, nullptr, 6, nullptr);
    xTaskCreate(controlTask, "app_ctrl", 7168, nullptr, 5, nullptr);
    xTaskCreate(statusLedTask, "status_led", 4096, nullptr, 4, nullptr);
    xTaskCreate(chipTemperatureTask, "chip_temp", 4096, nullptr, 3, nullptr);
#ifdef C5_DIAGNOSTICS
    xTaskCreate(benchTask, "usb_diag", 6144, nullptr, 9, nullptr);
#endif

    if (uartOk) {
        if (!startRawForwarder()) ESP_LOGW(kTag, "Raw UART uses synchronous UDP");
        xTaskCreate(uart1BridgeTask, "uart1_bridge", 6144, nullptr, 8, nullptr);
        if (kEnableSecondUartBridge) {
            xTaskCreate(uart2BridgeTask, "uart0_bridge", 6144, nullptr, 8, nullptr);
        }
    }
    if (canOk) {
        if (xTaskCreate(canBridgeTask, "can_bridge", 4096, nullptr, 8, nullptr) != pdPASS) {
            ESP_LOGE(kTag, "Failed to create can_bridge task");
            withAppState([&](AppState &state) {
                state.canStarted = false;
            });
        }
    }
    if (kEnableNetworkStartup && kEnableUdpRx) {
        xTaskCreate(wifiWatchTask, "wifi_watch", 8192, nullptr, 2, nullptr);
    }
    ESP_LOGI(kTag,
             "Wireless UDP serial bridge start: sta=%s uart1=TX26/RX25 uart0=TX11/RX12 uart=%d can=%d lcd=%d net=async",
             kWifiSsid,
             uartOk ? 1 : 0,
             canOk ? 1 : 0,
             displayOk ? 1 : 0);
    debugUsbWrite("[DBG] AppMain startup tasks launched\r\n");
}
