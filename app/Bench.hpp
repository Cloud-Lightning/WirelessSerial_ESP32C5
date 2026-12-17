#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include "Can.hpp"
namespace wireless_serial {
void benchCanReceive(const CanFrame &frame);
bool benchUdpEcho(const char *data, std::size_t length, const std::array<std::uint8_t,4> &source,
                  std::uint16_t port);
void benchTask(void *);
bool benchEnabled(unsigned channel);
bool benchReceive(unsigned channel, const std::uint8_t *data, unsigned count);
}
