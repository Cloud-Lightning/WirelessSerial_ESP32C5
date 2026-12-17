#ifndef WIRELESS_SERIAL_APP_NETWORK_HPP
#define WIRELESS_SERIAL_APP_NETWORK_HPP

#include "AppConfig.hpp"
#include "Common.hpp"

extern "C" {
#include "esp_err.h"
}

namespace wireless_serial {

const char *bandName(WifiBand band);
esp_err_t startWifiAp(WifiBand band);
esp_err_t startConfigAp();
esp_err_t connectWifiSta();
esp_err_t connectWifiStaOnly(WifiBand preferredBand);
esp_err_t applyWifiMode(WifiMode mode, WifiBand preferredBand);
esp_err_t reconnectWifiSta(WifiBand preferredBand);
bool requestWifiModeApply(WifiMode mode, WifiBand preferredBand);
bool requestNetworkReconnect(WifiBand preferredBand);
bool requestWifiPresetSwitch(std::uint8_t slot);
bool initUdpBridge();
void udpSendText(const char *text);
void udpSendBytes(ByteView data);
bool udpSendBytesToPort(ByteView data, std::uint16_t remotePort);
bool startRawForwarder();
bool queueRawBytes(ByteView data);
std::uint32_t rawForwardErrors();
std::uint32_t rawQueueDrops();
std::uint32_t rawSendRetries();
std::uint32_t rawQueueHighWater();
std::uint32_t rawOldestAgeMs();
std::uint32_t rawLastSendUs();
std::uint32_t rawMaxSendUs();
std::uint32_t rawSendFailures();
void flushRawQueue();
void resetRawTelemetry();
void syncWifiStatusFromDriver();
void udpRxTask(void *);
void wifiWatchTask(void *);

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_NETWORK_HPP */
