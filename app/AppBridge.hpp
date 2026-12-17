#ifndef WIRELESS_SERIAL_APP_BRIDGE_HPP
#define WIRELESS_SERIAL_APP_BRIDGE_HPP

#include "Can.hpp"

#include <cstddef>
#include <cstdint>

namespace wireless_serial {

bool initUartBridge();
bool reinitUartBridge(std::uint32_t baudrate);
bool initCanBridge();
bool reinitCanBridge();
bool parseCanCommand(const char *text, CanFrame *out);
bool sendUartCommand(const std::uint8_t *data, std::size_t length, Status *writeStatus = nullptr);
bool sendCanCommand(const CanFrame &can, Status *writeStatus = nullptr);
void uart1BridgeTask(void *);
void uart2BridgeTask(void *);
void canBridgeTask(void *);

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_BRIDGE_HPP */
