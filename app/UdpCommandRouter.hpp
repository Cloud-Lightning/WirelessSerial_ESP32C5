#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace wireless_serial {

struct CanCommandFrame {
    std::uint32_t id = 0;
    std::uint8_t dlc = 0;
    std::array<std::uint8_t, 64> data{};
    bool extendedId = false;
    bool fdFrame = false;
    bool bitrateSwitch = false;
    bool remoteFrame = false;
};

namespace detail {

inline int hexNibble(std::uint8_t ch)
{
    if (ch >= static_cast<std::uint8_t>('0') && ch <= static_cast<std::uint8_t>('9')) {
        return static_cast<int>(ch - static_cast<std::uint8_t>('0'));
    }
    if (ch >= static_cast<std::uint8_t>('a') && ch <= static_cast<std::uint8_t>('f')) {
        return static_cast<int>(ch - static_cast<std::uint8_t>('a')) + 10;
    }
    if (ch >= static_cast<std::uint8_t>('A') && ch <= static_cast<std::uint8_t>('F')) {
        return static_cast<int>(ch - static_cast<std::uint8_t>('A')) + 10;
    }
    return -1;
}

inline bool hasEmbeddedNul(const std::uint8_t *data, std::size_t length)
{
    for (std::size_t i = 0; i < length; ++i) {
        if (data[i] == 0U) {
            return true;
        }
    }
    return false;
}

inline std::size_t trimTrailingCrLf(const std::uint8_t *data, std::size_t length)
{
    while (length > 0U && (data[length - 1U] == static_cast<std::uint8_t>('\r') ||
                           data[length - 1U] == static_cast<std::uint8_t>('\n'))) {
        --length;
    }
    return length;
}

inline bool startsWith(const std::uint8_t *data, std::size_t length, const char *prefix, std::size_t prefixLen)
{
    return length >= prefixLen && std::memcmp(data, prefix, prefixLen) == 0;
}

} // namespace detail

inline bool parseCanCommandBytes(const std::uint8_t *data,
                                 std::size_t length,
                                 bool canFdEnabled,
                                 bool canBitrateSwitch,
                                 CanCommandFrame *out)
{
    if (data == nullptr || out == nullptr || length == 0U) {
        return false;
    }
    if (detail::hasEmbeddedNul(data, length)) {
        return false;
    }

    const std::size_t trimmedLen = detail::trimTrailingCrLf(data, length);
    if (!detail::startsWith(data, trimmedLen, "CAN:", 4U)) {
        return false;
    }

    std::size_t hashPos = trimmedLen;
    for (std::size_t i = 4U; i < trimmedLen; ++i) {
        if (data[i] == static_cast<std::uint8_t>('#')) {
            hashPos = i;
            break;
        }
    }
    if (hashPos == trimmedLen) {
        return false;
    }

    const std::size_t idLen = hashPos - 4U;
    if (idLen == 0U || idLen > 8U) {
        return false;
    }

    std::uint32_t id = 0U;
    for (std::size_t i = 4U; i < hashPos; ++i) {
        const int nib = detail::hexNibble(data[i]);
        if (nib < 0) {
            return false;
        }
        id = (id << 4U) | static_cast<std::uint32_t>(nib);
    }
    if (id > 0x1FFFFFFFUL) {
        return false;
    }

    CanCommandFrame frame{};
    frame.id = id;
    frame.extendedId = id > 0x7FFUL;
    frame.fdFrame = canFdEnabled;
    frame.bitrateSwitch = canFdEnabled && canBitrateSwitch;

    std::size_t pos = hashPos + 1U;
    while (pos < trimmedLen) {
        const std::uint8_t ch = data[pos];
        if (ch == static_cast<std::uint8_t>(' ') ||
            ch == static_cast<std::uint8_t>(',') ||
            ch == static_cast<std::uint8_t>(':')) {
            ++pos;
            continue;
        }
        if (pos + 1U >= trimmedLen) {
            return false;
        }
        if (frame.dlc >= frame.data.size()) {
            return false;
        }
        const int high = detail::hexNibble(data[pos]);
        const int low = detail::hexNibble(data[pos + 1U]);
        if (high < 0 || low < 0) {
            return false;
        }
        frame.data[frame.dlc] = static_cast<std::uint8_t>((high << 4) | low);
        frame.dlc += 1U;
        pos += 2U;
    }

    if (frame.dlc == 0U) {
        return false;
    }
    if (!canFdEnabled && frame.dlc > 8U) {
        return false;
    }

    *out = frame;
    return true;
}

template <typename Actions>
inline void routeUdpPacket(const std::uint8_t *data,
                           std::size_t length,
                           bool canFdEnabled,
                           bool canBitrateSwitch,
                           Actions &&actions)
{
    if (data == nullptr || length == 0U) {
        return;
    }

    if (detail::startsWith(data, length, "UART:", 5U)) {
        const bool ok = actions.sendUart(data + 5U, length - 5U);
        actions.sendUdpText(ok ? "uart_status:1\n" : "uart_status:0,uart_error:write\n");
        return;
    }

    if (detail::startsWith(data, length, "CAN:", 4U)) {
        CanCommandFrame frame{};
        if (!parseCanCommandBytes(data, length, canFdEnabled, canBitrateSwitch, &frame)) {
            actions.sendUdpText("can_status:0,can_error:parse\n");
            return;
        }
        int statusCode = 0;
        if (actions.sendCan(frame, &statusCode)) {
            char ack[128]{};
            std::snprintf(ack,
                          sizeof(ack),
                          "can_status:1,can_tx_id:0x%03lX,can_tx_len:%u,can_tx_fd:%u,can_tx_brs:%u,can_tx_ext:%u,can_tx_rtr:%u\n",
                          static_cast<unsigned long>(frame.id),
                          static_cast<unsigned>(frame.dlc),
                          frame.fdFrame ? 1U : 0U,
                          frame.bitrateSwitch ? 1U : 0U,
                          frame.extendedId ? 1U : 0U,
                          frame.remoteFrame ? 1U : 0U);
            actions.sendUdpText(ack);
        } else {
            char err[80]{};
            std::snprintf(err, sizeof(err), "can_status:0,can_error:%d\n", statusCode);
            actions.sendUdpText(err);
        }
        return;
    }

    if (!detail::hasEmbeddedNul(data, length)) {
        const std::size_t trimmedLen = detail::trimTrailingCrLf(data, length);
        const std::string_view cmd(reinterpret_cast<const char *>(data), trimmedLen);
        if (cmd == "BAND:2G" || cmd == "BAND:2.4G") {
            actions.setWifiBand2G();
            return;
        }
        if (cmd == "BAND:5G") {
            actions.setWifiBand5G();
            return;
        }
        if (cmd == "PING" || cmd == "UDP_TEST") {
            actions.sendUdpText("udp_pong:1\n");
            return;
        }
    }

    actions.sendUart(data, length);
}

} // namespace wireless_serial
