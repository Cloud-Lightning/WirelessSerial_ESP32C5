#ifndef WIRELESS_SERIAL_APP_UI_HPP
#define WIRELESS_SERIAL_APP_UI_HPP

#include <cstddef>
#include <cstdint>

namespace wireless_serial {

struct UiDiagSnapshot {
    std::uint64_t totalFrames = 0U;
    std::uint32_t queuePeak = 0U;
    std::uint32_t queueDrops = 0U;
    std::uint32_t queueCoalesced = 0U;
    std::uint8_t editMode = 0U;
    std::uint8_t windowStart = 0U;
    std::uint8_t menuIndex = 0U;
    int focusX = 0;
    int focusY = 0;
    int focusW = 0;
    int focusH = 0;
    std::uint32_t brightnessChanges = 0U;
    int lastFlushX = 0;
    int lastFlushY = 0;
    int lastFlushW = 0;
    int lastFlushH = 0;
};

bool initDisplay();
#ifdef C5_DIAGNOSTICS
void startDisplayTest();
void testPageSlide(bool back);
void startMenuWalkthroughTest();
void injectUiEvent(int code);
#endif
UiDiagSnapshot uiDiagSnapshot();
bool copyScreenFramebuffer(std::uint8_t *dst, std::size_t size);
void requestUiRefresh();
void requestBootMediaPlayback();
void markBootNetworkReady();
bool isBootNetworkReady();
void displayTask(void *);
void buttonTask(void *);
void statusLedTask(void *);
void controlTask(void *);

} // namespace wireless_serial

#endif /* WIRELESS_SERIAL_APP_UI_HPP */
