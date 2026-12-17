#include "AppTelemetry.hpp"

#include "AppConfig.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"

#include <cstdio>

extern "C" {
#include "driver/temperature_sensor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}

namespace wireless_serial {

void chipTemperatureTask(void *)
{
    constexpr int kTempRangeMinC = 20;
    constexpr int kTempRangeMaxC = 80;

    temperature_sensor_handle_t sensor = nullptr;
    temperature_sensor_config_t config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(kTempRangeMinC, kTempRangeMaxC);
    esp_err_t status = temperature_sensor_install(&config, &sensor);
    if (status != ESP_OK) {
        ESP_LOGE(kTag, "chip temp sensor install failed err=%s", esp_err_to_name(status));
        vTaskDelete(nullptr);
        return;
    }

    status = temperature_sensor_enable(sensor);
    if (status != ESP_OK) {
        ESP_LOGE(kTag, "chip temp sensor enable failed err=%s", esp_err_to_name(status));
        static_cast<void>(temperature_sensor_uninstall(sensor));
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(kTag, "chip temp sensor enabled range=%d..%dC", kTempRangeMinC, kTempRangeMaxC);
    debugUsbWrite("[DBG] chip temp sensor enabled\r\n");

    while (true) {
        syncWifiStatusFromDriver();
        float celsius = 0.0F;
        status = temperature_sensor_get_celsius(sensor, &celsius);
        const AppState state = copyAppState();
        if (status == ESP_OK) {
            ESP_LOGI(kTag, "chip_temp_c=%.2f wifi_band=%s ip=%s uart_phy=%lu uart1_phy=%lu uart0_phy=%lu uart_rx=%lu can_rx=%lu",
                     static_cast<double>(celsius),
                     bandName(state.band),
                     state.ip,
                     static_cast<unsigned long>(state.uartPhysicalRxBytes),
                     static_cast<unsigned long>(state.uart1PhysicalRxBytes),
                     static_cast<unsigned long>(state.uart2PhysicalRxBytes),
                     static_cast<unsigned long>(state.uartRxBytes),
                     static_cast<unsigned long>(state.canRxFrames));
            char line[160]{};
            std::snprintf(line,
                          sizeof(line),
                          "[DBG] alive temp=%.2f band=%s ip=%s uart_phy=%lu u1=%lu u0=%lu uart=%lu can=%lu\r\n",
                          static_cast<double>(celsius),
                          bandName(state.band),
                          state.ip,
                          static_cast<unsigned long>(state.uartPhysicalRxBytes),
                          static_cast<unsigned long>(state.uart1PhysicalRxBytes),
                          static_cast<unsigned long>(state.uart2PhysicalRxBytes),
                          static_cast<unsigned long>(state.uartRxBytes),
                          static_cast<unsigned long>(state.canRxFrames));
            debugUsbWrite(line);
        } else {
            ESP_LOGW(kTag, "chip temp read failed err=%s", esp_err_to_name(status));
            debugUsbWrite("[DBG] chip temp read failed\r\n");
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

} // namespace wireless_serial
