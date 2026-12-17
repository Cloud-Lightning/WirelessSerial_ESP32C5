#include "../app/UdpCommandRouter.hpp"
#include "../app/AppSettings.hpp"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

namespace {

struct SpyActions {
    std::vector<std::vector<std::uint8_t>> uartWrites;
    std::vector<wireless_serial::CanCommandFrame> canWrites;
    std::vector<std::string> udpReplies;
    int band2GCount = 0;
    int band5GCount = 0;
    bool uartResult = true;
    bool canResult = true;
    int canErrCode = 0;

    bool sendUart(const std::uint8_t *payload, std::size_t size)
    {
        uartWrites.emplace_back(payload, payload + size);
        return uartResult;
    }

    bool sendCan(const wireless_serial::CanCommandFrame &frame, int *statusCode)
    {
        canWrites.push_back(frame);
        if (statusCode != nullptr) {
            *statusCode = canErrCode;
        }
        return canResult;
    }

    void sendUdpText(const char *text)
    {
        udpReplies.emplace_back(text);
    }

    void setWifiBand2G()
    {
        ++band2GCount;
    }

    void setWifiBand5G()
    {
        ++band5GCount;
    }
};

void routeStr(const std::string &s, bool canFd, bool brs, SpyActions &spy)
{
    wireless_serial::routeUdpPacket(
        reinterpret_cast<const std::uint8_t *>(s.data()),
        s.size(),
        canFd,
        brs,
        spy);
}

void routeBytes(const std::vector<std::uint8_t> &bytes, bool canFd, bool brs, SpyActions &spy)
{
    wireless_serial::routeUdpPacket(bytes.data(), bytes.size(), canFd, brs, spy);
}

} // namespace

int main()
{
    // 1. Valid CAN frame: none, LF, CRLF
    for (const std::string suffix : {"", "\n", "\r\n"}) {
        SpyActions spy;
        routeStr("CAN:652#C55A05FA526F746F" + suffix, false, false, spy);
        assert(spy.uartWrites.empty());
        assert(spy.canWrites.size() == 1);
        assert(spy.canWrites[0].id == 0x652U);
        assert(spy.canWrites[0].dlc == 8U);
        assert(spy.canWrites[0].data[0] == 0xC5U);
        assert(spy.canWrites[0].data[7] == 0x6FU);
        assert(spy.udpReplies.size() == 1);
        assert(spy.udpReplies[0].rfind("can_status:1,", 0) == 0);
    }

    // 2. Odd hex digits in CAN: must fail with parse error and NEVER write UART or CAN
    {
        SpyActions spy;
        routeStr("CAN:652#ABC", false, false, spy);
        assert(spy.uartWrites.empty());
        assert(spy.canWrites.empty());
        assert(spy.udpReplies.size() == 1);
        assert(spy.udpReplies[0] == "can_status:0,can_error:parse\n");
    }

    // 3. Embedded NUL in CAN: must fail with parse error and NEVER write UART or CAN
    {
        SpyActions spy;
        std::vector<std::uint8_t> pkt = {'C', 'A', 'N', ':', '6', '5', '2', '#', 'C', '5', 0x00, '5', 'A'};
        routeBytes(pkt, false, false, spy);
        assert(spy.uartWrites.empty());
        assert(spy.canWrites.empty());
        assert(spy.udpReplies.size() == 1);
        assert(spy.udpReplies[0] == "can_status:0,can_error:parse\n");
    }

    // 4. 64-byte spaced FD frame (>160 bytes total packet) in FD mode vs Classic mode
    {
        std::string fdCmd = "CAN:123#";
        for (int i = 0; i < 64; ++i) {
            if (i > 0) fdCmd += ' ';
            fdCmd += "A5";
        }
        assert(fdCmd.size() > 160U);

        SpyActions fdSpy;
        routeStr(fdCmd, true, true, fdSpy);
        assert(fdSpy.uartWrites.empty());
        assert(fdSpy.canWrites.size() == 1);
        assert(fdSpy.canWrites[0].dlc == 64U);
        assert(fdSpy.canWrites[0].fdFrame);
        assert(fdSpy.canWrites[0].bitrateSwitch);
        assert(fdSpy.canWrites[0].data[63] == 0xA5U);
        assert(fdSpy.udpReplies.size() == 1);
        assert(fdSpy.udpReplies[0].rfind("can_status:1,can_tx_id:0x123,can_tx_len:64,can_tx_fd:1,can_tx_brs:1", 0) == 0);

        SpyActions classicSpy;
        routeStr(fdCmd, false, false, classicSpy);
        assert(classicSpy.uartWrites.empty());
        assert(classicSpy.canWrites.empty());
        assert(classicSpy.udpReplies.size() == 1);
        assert(classicSpy.udpReplies[0] == "can_status:0,can_error:parse\n");
    }

    // 5. UART: prefix preserves embedded NUL, LF, arbitrary binary
    {
        SpyActions spy;
        std::vector<std::uint8_t> pkt = {'U', 'A', 'R', 'T', ':', 0x00, 0x0A, 0xFF};
        routeBytes(pkt, false, false, spy);
        assert(spy.canWrites.empty());
        assert(spy.uartWrites.size() == 1);
        assert((spy.uartWrites[0] == std::vector<std::uint8_t>{0x00, 0x0A, 0xFF}));
        assert(spy.udpReplies.size() == 1);
        assert(spy.udpReplies[0] == "uart_status:1\n");
    }

    // 6. Exact PING vs raw payload starting with PING
    {
        SpyActions pingSpy;
        routeStr("PING\r\n", false, false, pingSpy);
        assert(pingSpy.uartWrites.empty());
        assert(pingSpy.canWrites.empty());
        assert(pingSpy.udpReplies.size() == 1);
        assert(pingSpy.udpReplies[0] == "udp_pong:1\n");

        SpyActions rawSpy;
        routeStr("PING...", false, false, rawSpy);
        assert(rawSpy.canWrites.empty());
        assert(rawSpy.udpReplies.empty());
        assert(rawSpy.uartWrites.size() == 1);
        assert((rawSpy.uartWrites[0] == std::vector<std::uint8_t>{'P', 'I', 'N', 'G', '.', '.', '.'}));
    }

    // 7. BAND commands exact match only
    {
        SpyActions bandSpy;
        routeStr("BAND:5G\n", false, false, bandSpy);
        assert(bandSpy.band5GCount == 1);
        assert(bandSpy.uartWrites.empty());

        SpyActions rawBandSpy;
        routeStr("BAND:5G_EXTRA", false, false, rawBandSpy);
        assert(rawBandSpy.band5GCount == 0);
        assert(rawBandSpy.uartWrites.size() == 1);
    }

    // 8. Page sanitizer whitelist (CommHub/ToolHub valid; MediaPreview/unknown -> Status)
    {
        using wireless_serial::ScreenPage;
        using wireless_serial::sanitizeRestorablePage;
        assert(sanitizeRestorablePage(static_cast<std::uint8_t>(ScreenPage::Status)) == ScreenPage::Status);
        assert(sanitizeRestorablePage(static_cast<std::uint8_t>(ScreenPage::Style)) == ScreenPage::Style);
        assert(sanitizeRestorablePage(static_cast<std::uint8_t>(ScreenPage::CommHub)) == ScreenPage::CommHub);
        assert(sanitizeRestorablePage(static_cast<std::uint8_t>(ScreenPage::ToolHub)) == ScreenPage::ToolHub);
        assert(sanitizeRestorablePage(static_cast<std::uint8_t>(ScreenPage::MediaPreview)) == ScreenPage::Status);
        assert(sanitizeRestorablePage(255U) == ScreenPage::Status);
    }

    std::cout << "test_udp_router: all assertions passed\n";
    return 0;
}
