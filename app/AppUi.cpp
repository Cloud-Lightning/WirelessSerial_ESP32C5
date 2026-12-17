#include "AppUi.hpp"

#include "AppBridge.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"
#include "AppSettings.hpp"
#include "AppStorage.hpp"

#include "LvglDisplay.hpp"
#include "LvglPort.hpp"
#include "LvglTheme.hpp"

#include <algorithm>
#include <atomic>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <sys/stat.h>

extern "C" {
#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
}

namespace wireless_serial {

namespace {

enum class UiEvent : std::uint8_t {
    Next,
    Prev,
    Enter,
    Back,
    Field,
    SystemMenu,
    Pinout,
};

enum class ControlActionType : std::uint8_t {
    WifiReconnect,
    ApplyWifi,
    ApplyUartBaud,
    ApplyCan,
};

enum class MediaPreviewSource : std::uint8_t {
    BuiltinGif,
    BuiltinImage,
    UploadedGif,
    UploadedBmp,
    Auto,
};

enum class MediaDeleteTarget : std::uint8_t {
    None,
    Gif,
    Bmp,
};

struct ControlAction {
    ControlActionType type;
    WifiBand band;
    WifiMode wifiMode;
    std::uint32_t baud;
};

struct UiRow {
    lv_obj_t *box = nullptr;
    lv_obj_t *accentLine = nullptr;
    lv_obj_t *iconGlyph = nullptr;
    lv_obj_t *title = nullptr;
    lv_obj_t *value = nullptr;
    lv_obj_t *suffix = nullptr;
    char iconText[16] = "";
    char titleText[24] = "";
    char valueText[48] = "";
    char suffixText[16] = "";
    int baseX = 0;
    int baseY = 0;
    int width = 0;
    int height = 0;
    bool selected = false;
    bool accent = false;
    bool styleValid = false;
    bool styleSelected = false;
    bool styleHomeRow = false;
    bool styleLight = false;
    bool styleEdit = false;
    ScreenPage stylePage = ScreenPage::Status;
    const lv_font_t *iconFont = nullptr;
    const lv_font_t *titleFont = nullptr;
    const lv_font_t *valueFont = nullptr;
    const lv_font_t *suffixFont = nullptr;
};

struct HomeRow {
    lv_obj_t *box = nullptr;
    lv_obj_t *icon = nullptr;
    lv_obj_t *title = nullptr;
    lv_obj_t *value = nullptr;
    char iconText[16] = "";
    char titleText[24] = "";
    char valueText[48] = "";
    bool selected = false;
    bool ipLayout = false;
    bool styled = false;
};

struct IpRow {
    lv_obj_t *box = nullptr;
    lv_obj_t *title = nullptr;
    lv_obj_t *value = nullptr;
    lv_obj_t *suffix = nullptr;
    char titleText[16] = "";
    char valueText[32] = "";
    char suffixText[8] = "";
    bool selected = false;
    bool styled = false;
    bool styleLight = false;
    bool styleEdit = false;
    ScreenPage stylePage = ScreenPage::Status;
};

constexpr int kVisibleRows = 6;
constexpr int kRowHeight = 15;
constexpr int kRowGap = 1;
constexpr int kPanelX = 0;
constexpr int kPanelY = 0;
constexpr int kPanelW = 128;
constexpr int kPanelH = 128;
constexpr int kBodyX = 3;
constexpr int kBodyY = 22;
constexpr int kBodyW = 119;
constexpr int kCardW = kBodyW;
constexpr int kCardStepX = 0;
constexpr int kMenuRowHeight = 24;
constexpr int kMenuRowStep = 25;
constexpr int kHomeBodyY = 22;
constexpr int kHomeRowHeight = 24;
constexpr int kHomeRowStep = 25;
constexpr int kHomeRowX = 3;
constexpr int kHomeRowY = 22;
constexpr int kHomeRowW = 119;
constexpr int kHomeRowH = 24;
constexpr int kHomeRowStepY = 25;
constexpr int kHomeIconX = 0;
constexpr int kHomeIconY = 3;
constexpr int kHomeIconW = 19;
constexpr int kHomeTitleX = 19;
constexpr int kHomeTitleY = 3;
constexpr int kHomeTitleW = 32;
constexpr int kHomeValueX = 51;
constexpr int kHomeValueY = 4;
constexpr int kHomeValueW = 66;
constexpr int kIpRowX = 4;
constexpr int kIpRowW = 118;
constexpr int kIpNetRowH = 34;
constexpr int kIpUdpY = 24;
constexpr int kIpApY = 61;
constexpr int kIpBackY = 101;
constexpr int kIpBackH = 22;
constexpr int kTitleH = 18;
constexpr int kAccentLineY = 18;
constexpr int kScrollTrackX = 125;
constexpr int kScrollTrackY = 24;
constexpr int kScrollTrackH = 98;
constexpr std::uint32_t kDisplayBufferRows = 16U;
constexpr std::uint32_t kUiFramePeriodMs = 16U;
constexpr std::uint32_t kUiFrameLateSlackMs = 4U;
constexpr std::uint32_t kEncoderStartupIgnoreMs = 300U;
constexpr std::int64_t kLiveStatusRefreshMinUs = 200000;
constexpr std::uint32_t kFrameRate = 60;
std::uint32_t g_completedFrames = 0;
std::atomic<std::uint64_t> g_totalCompletedFrames{0};
std::uint32_t g_flushBlocks = 0;
std::uint32_t g_flushErrors = 0;
std::uint64_t g_busTimeUs = 0;
std::atomic<std::uint32_t> g_queuePeak{0};
std::atomic<std::uint32_t> g_queueDrops{0};
std::atomic<std::uint32_t> g_queueCoalesced{0};
std::int64_t g_lastMoveUs = 0;
int g_focusAnimTargetY = -1;
UiTheme g_activeTheme = UiTheme::Sky;
UiTheme g_previewOriginalTheme = UiTheme::Sky;
UiTheme g_previewCurrentTheme = UiTheme::Sky;
std::uint8_t g_origBrightness = 100U;
std::uint8_t g_editBrightness = 100U;
std::uint8_t g_origAnimation = 75U;
std::uint8_t g_editAnimation = 75U;
std::uint8_t g_origIdleSec = 15U;
std::uint8_t g_editIdleSec = 15U;
portMUX_TYPE g_diagMux = portMUX_INITIALIZER_UNLOCKED;
UiDiagSnapshot g_publishedDiag{};
int g_lastFlushX = 0;
int g_lastFlushY = 0;
int g_lastFlushW = 0;
int g_lastFlushH = 0;
#ifdef C5_DIAGNOSTICS
std::atomic<bool> g_testDisplay{false};
std::atomic<bool> g_testMenu{false};
#endif
bool g_failedFrame = false;
constexpr std::uint32_t kSlowFrameHandlerUs = 5000U;
constexpr std::uint32_t kMaxLvglTickStepMs = 50U;
constexpr std::uint8_t kBaudEditDigits = 7U;
constexpr std::size_t kScreenPageCount = static_cast<std::size_t>(ScreenPage::MainMenu) + 1U;
constexpr std::int64_t kIdleReturnToStatusUs = 15LL * 1000000LL;

LvglDisplay g_lvglDisplay(g_lcd);

// Cached pixels are already in the panel's RGB565 byte order.
constexpr size_t kLineBytes = kDisplayWidth * 2U;
constexpr size_t kPageBytes = kLineBytes * kDisplayHeight;
struct PageSlide {
    std::uint8_t *current = nullptr;
    std::uint8_t *previous = nullptr;
    std::uint8_t *output = nullptr;
    std::uint8_t *published = nullptr;
    bool valid = false;
    bool pending = false;
    bool back = false;
    bool horizontal = true;
    bool keepHeader = false;
    unsigned frame = 0;
    int64_t started = 0;
};
PageSlide slide;
std::uint8_t *g_dmaFlushBuf = nullptr;

void presentSlide()
{
    constexpr unsigned steps = 10;
    if (!slide.frame) return;
    const unsigned remaining = steps - slide.frame;
    if (slide.horizontal) {
        const size_t shiftPx = kDisplayWidth - kDisplayWidth * remaining * remaining / (steps * steps);
        const size_t nextBytes = shiftPx * 2U;
        const size_t oldBytes = kLineBytes - nextBytes;
        const size_t yStart = slide.keepHeader ? static_cast<size_t>(kBodyY) : 0U;
        if (yStart > 0U) {
            std::memcpy(slide.output, slide.current, yStart * kLineBytes);
        }
        for (size_t y = yStart; y < kDisplayHeight; ++y) {
            auto *outRow = slide.output + y * kLineBytes;
            const auto *prevRow = slide.previous + y * kLineBytes;
            const auto *currRow = slide.current + y * kLineBytes;
            if (slide.back) {
                if (nextBytes > 0U) std::memcpy(outRow, currRow + oldBytes, nextBytes);
                if (oldBytes > 0U) std::memcpy(outRow + nextBytes, prevRow, oldBytes);
            } else {
                if (oldBytes > 0U) std::memcpy(outRow, prevRow + nextBytes, oldBytes);
                if (nextBytes > 0U) std::memcpy(outRow + oldBytes, currRow, nextBytes);
            }
        }
    } else {
        const size_t shift = kDisplayHeight - kDisplayHeight * remaining * remaining / (steps * steps);
        const size_t nextBytes = shift * kLineBytes;
        const size_t oldBytes = kPageBytes - nextBytes;
        if (slide.back) {
            std::memcpy(slide.output, slide.current + oldBytes, nextBytes);
            std::memcpy(slide.output + nextBytes, slide.previous, oldBytes);
        } else {
            std::memcpy(slide.output, slide.previous + nextBytes, oldBytes);
            std::memcpy(slide.output + oldBytes, slide.current, nextBytes);
        }
    }
    const auto start = esp_timer_get_time();
    Status status = Status::Ok;
    if (g_dmaFlushBuf != nullptr) {
        for (size_t y = 0; y < kDisplayHeight; y += kDisplayBufferRows) {
            const size_t rows = std::min<size_t>(kDisplayBufferRows, kDisplayHeight - y);
            const size_t stripBytes = rows * kLineBytes;
            std::memcpy(g_dmaFlushBuf, slide.output + y * kLineBytes, stripBytes);
            status = g_lvglDisplay.flush(0, static_cast<std::uint16_t>(y), kDisplayWidth,
                                         static_cast<std::uint16_t>(rows), ByteView(g_dmaFlushBuf, stripBytes));
            if (status != Status::Ok) break;
        }
    } else {
        status = g_lvglDisplay.flush(0, 0, kDisplayWidth, kDisplayHeight, ByteView(slide.output, kPageBytes));
    }
    g_busTimeUs += esp_timer_get_time() - start;
    ++g_flushBlocks;
    if (status != Status::Ok) {
        ++g_flushErrors;
        slide.frame = 0;
        lv_obj_invalidate(lv_screen_active());
        return;
    }
    ++g_completedFrames;
    g_totalCompletedFrames.fetch_add(1, std::memory_order_relaxed);
    g_lastFlushX = 0;
    g_lastFlushY = 0;
    g_lastFlushW = kDisplayWidth;
    g_lastFlushH = kDisplayHeight;
    if (slide.published != nullptr && slide.output != nullptr) {
        taskENTER_CRITICAL(&g_diagMux);
        std::memcpy(slide.published, slide.output, kPageBytes);
        taskEXIT_CRITICAL(&g_diagMux);
    }
    if (slide.frame == 1) slide.started = esp_timer_get_time();
    if (++slide.frame > steps) {
        slide.frame = 0;
#ifdef C5_DIAGNOSTICS
        ESP_LOGI(kTag,"SLIDE_RESULT frames=%u intervals=%u us=%lld", steps, steps-1,
                 (long long)(esp_timer_get_time()-slide.started));
#endif
    }
}
LvglPort g_lvglPort;
LvglTheme g_lvglTheme;

QueueHandle_t g_uiEvents = nullptr;
QueueHandle_t g_controlQueue = nullptr;
std::atomic<std::int32_t> g_encoderStepsPending{0};
std::uint8_t g_encRawState = 0U;
std::uint8_t g_encStableState = 0U;
std::uint8_t g_encLastStableState = 0U;
std::uint8_t g_encSameSamples = 0U;
std::int8_t g_encAccum = 0;
std::int8_t g_encLastDelta = 0;
std::int32_t g_encSamples = 0;
std::int32_t g_encStableTransitions = 0;
std::int32_t g_encReject = 0;
std::int32_t g_encEmitCw = 0;
std::int32_t g_encEmitCcw = 0;
std::int64_t g_encoderIgnoreUntilUs = 0;
esp_timer_handle_t g_encoderPollTimer = nullptr;

lv_obj_t *g_screen = nullptr;
lv_obj_t *g_panel = nullptr;
lv_obj_t *g_title = nullptr;
lv_obj_t *g_pageBadge = nullptr;
lv_obj_t *g_titleLine = nullptr;
lv_obj_t *g_titleAccentBar = nullptr;
bool g_activeLightTheme = false;
ScreenPage g_activeThemePage = ScreenPage::Status;
lv_obj_t *g_focusPill = nullptr;
lv_obj_t *g_wheelCenterCard = nullptr;
lv_obj_t *g_wheelIcon = nullptr;
lv_obj_t *g_wheelTitle = nullptr;
lv_obj_t *g_wheelSubtitle = nullptr;
lv_obj_t *g_wheelLeftPeek = nullptr;
lv_obj_t *g_wheelLeftIcon = nullptr;
lv_obj_t *g_wheelRightPeek = nullptr;
lv_obj_t *g_wheelRightIcon = nullptr;
lv_obj_t *g_wheelDots_unused = nullptr;
lv_obj_t *g_wheelOrbitRing = nullptr;
std::array<lv_obj_t *, 4> g_wheelNodes{};
std::array<lv_obj_t *, 4> g_wheelNodeIcons{};
bool g_wheelAnimPending = false;
std::int32_t g_wheelPosCur = 0;
std::int32_t g_wheelPosTarget = 0;
std::uint8_t g_wheelAnimTag = 0U;

void wheelArcAnimExec(void *, std::int32_t posMilli)
{
    g_wheelPosCur = posMilli;
    constexpr float kCx = 64.0f;
    constexpr float kCy = 148.0f;
    constexpr float kRadius = 112.0f;
    constexpr float kStepDeg = 24.5f;
    constexpr float kDegToRad = 0.0174532925f;
    for (std::size_t i = 0; i < g_wheelNodes.size(); ++i) {
        lv_obj_t *node = g_wheelNodes[i];
        if (node == nullptr) {
            continue;
        }
        const float raw = static_cast<float>(i) - (static_cast<float>(posMilli) * 0.001f);
        float d = std::fmod(raw, 4.0f);
        if (d >= 2.0f) d -= 4.0f;
        if (d < -2.0f) d += 4.0f;
        if (std::fabs(d) > 1.55f) {
            lv_obj_add_flag(node, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(node, LV_OBJ_FLAG_HIDDEN);
        const float rad = (d * kStepDeg) * kDegToRad;
        const float s = std::sin(rad);
        const float c = std::cos(rad);
        const float focus = std::max(0.0f, 1.0f - std::fabs(d));
        const int sz = 32 + static_cast<int>(24.0f * focus + 0.5f);
        const int px = static_cast<int>(kCx + kRadius * s + (s >= 0.0f ? 0.5f : -0.5f)) - (sz / 2);
        const int py = static_cast<int>(kCy - kRadius * c + (c >= 0.0f ? 0.5f : -0.5f)) - (sz / 2);
        lv_obj_set_pos(node, px, py);
        lv_obj_set_size(node, sz, sz);
    }
}

std::array<lv_obj_t *, 4> g_wheelDots{};
lv_obj_t *g_dashWifiIcon = nullptr;
lv_obj_t *g_dashNetMode = nullptr;
lv_obj_t *g_dashNetBand = nullptr;
lv_obj_t *g_dashIpLabel = nullptr;
std::array<lv_obj_t *, 3> g_dashRowIcons{};
std::array<lv_obj_t *, 3> g_dashRowTitles{};
std::array<lv_obj_t *, 3> g_dashRowValues{};
lv_obj_t *g_dashNavPill = nullptr;
lv_obj_t *g_dashNavLeft = nullptr;
lv_obj_t *g_dashNavTitle = nullptr;
lv_obj_t *g_dashNavRight = nullptr;
std::array<lv_obj_t *, 7> g_digitBoxes{};
std::array<lv_obj_t *, 7> g_digitLabels{};
lv_obj_t *g_digitUpArrow = nullptr;
lv_obj_t *g_digitDownArrow = nullptr;
lv_obj_t *g_digitUnitLabel = nullptr;
lv_obj_t *g_digitHintBar = nullptr;
lv_obj_t *g_digitHintLeft = nullptr;
lv_obj_t *g_digitHintRight = nullptr;
lv_obj_t *g_brightBarTrack = nullptr;
lv_obj_t *g_brightBarFill = nullptr;
lv_obj_t *g_themePreviewCard = nullptr;
lv_obj_t *g_themePreviewName = nullptr;
lv_obj_t *g_themePreviewIdx = nullptr;
lv_obj_t *g_themePreviewSample = nullptr;
lv_obj_t *g_themePreviewSampleTitle = nullptr;
lv_obj_t *g_themePreviewSampleVal = nullptr;
lv_obj_t *g_themePreviewHint = nullptr;
lv_obj_t *g_apIndicator = nullptr;
lv_obj_t *g_staIndicator = nullptr;
lv_obj_t *g_splitLine = nullptr;
lv_obj_t *g_scrollTrack = nullptr;
lv_obj_t *g_scrollThumb = nullptr;
lv_obj_t *g_mediaFrame = nullptr;
lv_obj_t *g_mediaImage = nullptr;
lv_obj_t *g_mediaGif = nullptr;
lv_obj_t *g_mediaText = nullptr;
lv_obj_t *g_mediaDeleteModal = nullptr;
lv_obj_t *g_mediaDeleteTitle = nullptr;
lv_obj_t *g_mediaDeleteOk = nullptr;
lv_obj_t *g_mediaDeleteCancel = nullptr;
std::array<lv_obj_t *, 4> g_pinGroups{};
std::array<std::array<lv_obj_t *, 4>, 4> g_pinLabels{};
std::array<std::array<lv_obj_t *, 3>, 4> g_pinRules{};
lv_fs_drv_t g_storageFsDrv{};
bool g_storageFsRegistered = false;
std::array<UiRow, kVisibleRows> g_rows{};
std::array<HomeRow, 5> g_homeRows{};
std::array<IpRow, 5> g_ipRows{};
std::array<IpRow, 3> g_uartEditRows{};
std::array<IpRow, 5> g_fixedRows{};

std::uint8_t g_menuIndex = 0U;
std::uint8_t g_statusMenuIndex = 0U;
std::array<std::uint8_t, kScreenPageCount> g_pageMenuIndex{};
std::atomic<bool> g_uiDirty{true};
bool g_pageTransition = false;
bool g_listMotion = false;
bool g_forceSelectionBounce = false;
bool g_selectionBounceFromValid = false;
bool g_selectionOnlyDirty = false;
bool g_displayFirstFramePending = false;
std::atomic<bool> g_bootMediaPlaybackPending{false};
std::atomic<bool> g_bootNetworkReady{false};
std::int64_t g_lastUserInputUs = 0;
bool g_startupUiHidden = true;
bool g_startupBootMediaHandled = false;
bool g_uiInitialized = false;
int g_lastMoveDirection = 1;
int g_selectionBounceFromY = 0;
ScreenPage g_lastRenderedPage = ScreenPage::Status;
ScreenPage g_mediaParent = ScreenPage::ToolHub;
ScreenPage g_pinoutParent = ScreenPage::ToolHub;
ScreenPage g_otaParent = ScreenPage::InfoOta;

enum class EditMode : std::uint8_t {
    None,
    Baud,
    UdpIp,
    UdpLocalPort,
    UdpRemotePort,
    ApIp,
    CanNominal,
    CanData,
    Animation,
    Brightness,
    IdleTimeout,
    ThemePreview,
};

enum class StyleRowId : std::uint8_t {
    Theme = 0U,
    Bright = 1U,
    Motion = 2U,
    Idle = 3U,
    Back = 4U,
};

std::uint8_t nextIdleTimeoutSec(std::uint8_t current, int direction)
{
    static constexpr std::array<std::uint8_t, 9> kOptions = {0U, 5U, 10U, 15U, 20U, 30U, 45U, 60U, 120U};
    std::size_t bestIdx = 0U;
    int bestDiff = 1000;
    for (std::size_t i = 0; i < kOptions.size(); ++i) {
        const int diff = std::abs(static_cast<int>(kOptions[i]) - static_cast<int>(current));
        if (diff < bestDiff) {
            bestDiff = diff;
            bestIdx = i;
        }
    }
    const int step = (direction >= 0) ? 1 : -1;
    const std::size_t nextIdx = (bestIdx + kOptions.size() + static_cast<std::size_t>(step)) % kOptions.size();
    return kOptions[nextIdx];
}

EditMode g_editMode = EditMode::None;
std::uint8_t g_editDigit = 0U;
std::uint8_t g_editOctet = 0U;
std::uint32_t g_editBaud = kDefaultMcuUartBaud;
std::uint32_t g_editCanRate = kCanNominalBitrate;
std::uint32_t g_editPort = kUdpLocalPort;
std::uint8_t g_editIp[4] = {0U, 0U, 0U, 0U};
MediaPreviewSource g_mediaPreview = MediaPreviewSource::Auto;
MediaPreviewSource g_mediaLoadedPreview = MediaPreviewSource::Auto;
MediaDeleteTarget g_mediaDeleteTarget = MediaDeleteTarget::None;
bool g_mediaDeleteConfirmOk = true;
bool g_bootPreviewActive = false;
std::uint32_t g_mediaFrameIndex = 0U;
std::int64_t g_mediaFrameLastUs = 0;
std::uint32_t g_statusSignature = 0U;
std::int64_t g_storageSignatureLastUs = 0;
std::uint32_t g_storageSignatureValue = 0U;
std::uint8_t g_appliedBrightness = 100U;
std::atomic<std::uint32_t> g_brightnessChanges{0};

constexpr std::uint32_t kWsaMagic = 0x31415357U; // "WSA1"
constexpr std::uint16_t kWsaWidth = 128U;
constexpr std::uint16_t kWsaHeight = 128U;
constexpr std::uint32_t kWsaFrameBytes = kWsaWidth * kWsaHeight * 2U;
constexpr std::uint32_t kWsaHeaderBytes = 16U;

FILE *g_wsaFile = nullptr;
char g_wsaLoadedName[kMediaFileNameSize]{};
std::uint16_t g_wsaFrameCount = 0U;
std::uint16_t g_wsaFrameDelayMs = 100U;
std::uint8_t *g_wsaFrameBuffer = nullptr;
lv_image_dsc_t g_wsaImageDsc{};

void enqueueControlAction(const ControlAction &action);

bool registerLvglStorageFs();

void hideMediaObjects();

bool storageReadyCb(lv_fs_drv_t *)
{
    return assetStorageReady();
}

void *storageOpenCb(lv_fs_drv_t *, const char * path, lv_fs_mode_t mode)
{
    if (path == nullptr) {
        return nullptr;
    }
    const char *flags = nullptr;
    if (mode == LV_FS_MODE_RD) {
        flags = "rb";
    } else if (mode == LV_FS_MODE_WR) {
        flags = "wb";
    } else {
        flags = "rb+";
    }
    const char *subPath = (path[0] == '/') ? (path + 1) : path;
    char fullPath[160]{};
    std::snprintf(fullPath, sizeof(fullPath), "%s/%s", kStorageBasePath, subPath);
    return std::fopen(fullPath, flags);
}

lv_fs_res_t storageCloseCb(lv_fs_drv_t *, void * file_p)
{
    if (file_p != nullptr) {
        std::fclose(static_cast<FILE *>(file_p));
    }
    return LV_FS_RES_OK;
}

lv_fs_res_t storageReadCb(lv_fs_drv_t *, void * file_p, void * buf, uint32_t btr, uint32_t * br)
{
    if ((file_p == nullptr) || (buf == nullptr) || (br == nullptr)) {
        return LV_FS_RES_INV_PARAM;
    }
    *br = static_cast<uint32_t>(std::fread(buf, 1, btr, static_cast<FILE *>(file_p)));
    return LV_FS_RES_OK;
}

lv_fs_res_t storageWriteCb(lv_fs_drv_t *, void * file_p, const void * buf, uint32_t btw, uint32_t * bw)
{
    if ((file_p == nullptr) || (buf == nullptr) || (bw == nullptr)) {
        return LV_FS_RES_INV_PARAM;
    }
    *bw = static_cast<uint32_t>(std::fwrite(buf, 1, btw, static_cast<FILE *>(file_p)));
    return LV_FS_RES_OK;
}

lv_fs_res_t storageSeekCb(lv_fs_drv_t *, void * file_p, uint32_t pos, lv_fs_whence_t whence)
{
    if (file_p == nullptr) {
        return LV_FS_RES_INV_PARAM;
    }
    const int origin = (whence == LV_FS_SEEK_SET) ? SEEK_SET : ((whence == LV_FS_SEEK_END) ? SEEK_END : SEEK_CUR);
    return (std::fseek(static_cast<FILE *>(file_p), static_cast<long>(pos), origin) == 0) ? LV_FS_RES_OK : LV_FS_RES_UNKNOWN;
}

lv_fs_res_t storageTellCb(lv_fs_drv_t *, void * file_p, uint32_t * pos_p)
{
    if ((file_p == nullptr) || (pos_p == nullptr)) {
        return LV_FS_RES_INV_PARAM;
    }
    const long pos = std::ftell(static_cast<FILE *>(file_p));
    if (pos < 0) {
        return LV_FS_RES_UNKNOWN;
    }
    *pos_p = static_cast<uint32_t>(pos);
    return LV_FS_RES_OK;
}

bool registerLvglStorageFs()
{
    if (g_storageFsRegistered) {
        return true;
    }
    if (!assetStorageReady()) {
        return false;
    }
    lv_fs_drv_init(&g_storageFsDrv);
    g_storageFsDrv.letter = 'S';
    g_storageFsDrv.ready_cb = storageReadyCb;
    g_storageFsDrv.open_cb = storageOpenCb;
    g_storageFsDrv.close_cb = storageCloseCb;
    g_storageFsDrv.read_cb = storageReadCb;
    g_storageFsDrv.write_cb = storageWriteCb;
    g_storageFsDrv.seek_cb = storageSeekCb;
    g_storageFsDrv.tell_cb = storageTellCb;
    lv_fs_drv_register(&g_storageFsDrv);
    g_storageFsRegistered = true;
    return true;
}

const char *pageName(ScreenPage page)
{
    switch (page) {
    case ScreenPage::Status:
        return "Live";
    case ScreenPage::MainMenu:
        return "Menu";
    case ScreenPage::CommHub:
        return "Connect";
    case ScreenPage::ToolHub:
        return "Tools";
    case ScreenPage::Wifi:
        return "Wi-Fi";
    case ScreenPage::Uart:
        return "UART";
    case ScreenPage::Data:
        return "Data";
    case ScreenPage::Ip:
        return "IP";
    case ScreenPage::Can:
        return "CAN";
    case ScreenPage::Pinout:
        return "Pinout";
    case ScreenPage::InfoOta:
        return "System";
    case ScreenPage::Ota:
        return "OTA";
    case ScreenPage::Media:
        return "Media";
    case ScreenPage::AboutInfo:
        return "Device";
    case ScreenPage::Style:
        return "Display";
        return "STYLE";
    case ScreenPage::MediaPreview:
        return "MEDIA";
    default:
        return "PAGE";
    }
}

const char *bandShort(WifiBand band)
{
    return (band == WifiBand::Ghz5) ? "5G" : "2.4G";
}

const char *wifiModeName(WifiMode mode)
{
    switch (mode) {
    case WifiMode::Ap:
        return "AP";
    case WifiMode::Sta:
        return "STA";
    case WifiMode::ApSta:
        return "APSTA";
    case WifiMode::Off:
    default:
        return "OFF";
    }
}

WifiMode nextWifiMode(WifiMode mode)
{
    switch (mode) {
    case WifiMode::Ap:
        return WifiMode::Sta;
    case WifiMode::Sta:
        return WifiMode::ApSta;
    case WifiMode::ApSta:
        return WifiMode::Off;
    case WifiMode::Off:
    default:
        return WifiMode::Ap;
    }
}

DataOutputMode nextDataMode(DataOutputMode current, int direction)
{
    constexpr std::array<DataOutputMode, 5> kModes = {
        DataOutputMode::Raw,
        DataOutputMode::A55a,
        DataOutputMode::AutoDetect,
        DataOutputMode::TextToA55a,
        DataOutputMode::FixedBinToA55a,
    };

    int index = 0;
    for (std::size_t i = 0; i < kModes.size(); ++i) {
        if (kModes[i] == current) {
            index = static_cast<int>(i);
            break;
        }
    }

    index += (direction >= 0) ? 1 : -1;
    if (index < 0) {
        index = static_cast<int>(kModes.size()) - 1;
    }
    if (index >= static_cast<int>(kModes.size())) {
        index = 0;
    }
    return kModes[static_cast<std::size_t>(index)];
}

UartBridgeChannel nextUartChannel(UartBridgeChannel current, int direction)
{
    constexpr std::array<UartBridgeChannel, 3> kChannels = {
        UartBridgeChannel::Uart1,
        UartBridgeChannel::Uart0,
        UartBridgeChannel::Both,
    };

    int index = 0;
    for (std::size_t i = 0; i < kChannels.size(); ++i) {
        if (kChannels[i] == current) {
            index = static_cast<int>(i);
            break;
        }
    }

    index += (direction >= 0) ? 1 : -1;
    if (index < 0) {
        index = static_cast<int>(kChannels.size()) - 1;
    }
    if (index >= static_cast<int>(kChannels.size())) {
        index = 0;
    }
    return kChannels[static_cast<std::size_t>(index)];
}

struct UiPalette {
    std::uint32_t screenBg;
    std::uint32_t panelBg;
    std::uint32_t headerLine;
    std::uint32_t cardBg;
    std::uint32_t cardBorder;
    std::uint32_t titleFg;
    std::uint32_t subFg;
    std::uint32_t rowTitleFg;
    std::uint32_t rowSelTitleFg;
    std::uint32_t rowValFg;
    std::uint32_t rowSelValFg;
    std::uint32_t peekBg;
    std::uint32_t peekBorder;
    std::uint32_t peekIcon;
    std::uint32_t dotOff;
    std::uint32_t badgeOffBg;
    std::uint32_t badgeOffFg;
    std::uint32_t badgeOnBg;
    std::uint32_t badgeOnFg;
    std::uint32_t scrollTrack;
    std::uint32_t selBgHex;
    std::uint32_t accentHex;
};

constexpr UiPalette kThemePalettes[kUiThemeCount] = {
    // 0: Sky
    {0xE5F1FF, 0xE5F1FF, 0xC6DCF5, 0xF2F8FF, 0xB8D4F5, 0x11294D, 0x4A698C, 0x11294D, 0x11294D, 0x4A698C,
     0x11294D, 0xD5E7FC, 0xB8D4F5, 0x4A698C, 0xB8D4F5, 0xD5E7FC, 0x4A698C, 0x327DB3, 0xFFFFFF, 0xCADCF0,
     0xC1DCFA, 0x327DB3},
    // 1: Pearl
    {0xFAFAFA, 0xFAFAFA, 0xDFE3E8, 0xFFFFFF, 0xD8DCE3, 0x292D33, 0x626A75, 0x292D33, 0x292D33, 0x626A75,
     0x292D33, 0xEFEFEF, 0xD8DCE3, 0x626A75, 0xD8DCE3, 0xECEEF2, 0x626A75, 0x537B71, 0xFFFFFF, 0xDFE3E8,
     0xE4E7EC, 0x537B71},
    // 2: Apricot
    {0xFFF4E5, 0xFFF4E5, 0xF0D7BF, 0xFFF9F0, 0xF0D2B6, 0x422B23, 0x7A594B, 0x422B23, 0x422B23, 0x7A594B,
     0x422B23, 0xFCE8D2, 0xF0D2B6, 0x7A594B, 0xF0D2B6, 0xFCE8D2, 0x7A594B, 0xAA6046, 0xFFFFFF, 0xEED7C2,
     0xFADFC6, 0xAA6046},
    // 3: Lilac
    {0xF1ECFF, 0xF1ECFF, 0xD7CAEF, 0xF8F5FF, 0xD4C4F0, 0x372547, 0x6B5480, 0x372547, 0x372547, 0x6B5480,
     0x372547, 0xE7DEFA, 0xD4C4F0, 0x6B5480, 0xD4C4F0, 0xE7DEFA, 0x6B5480, 0x7361AD, 0xFFFFFF, 0xDCD1F0,
     0xDFD1F7, 0x7361AD},
    // 4: Ocean
    {0x10263E, 0x10263E, 0x244563, 0x17324F, 0x244563, 0xEDF6FF, 0x8BA9C4, 0xEDF6FF, 0xEDF6FF, 0x8BA9C4,
     0xEDF6FF, 0x1A3857, 0x244563, 0x8BA9C4, 0x244563, 0x1A3857, 0x8BA9C4, 0x88DCCB, 0x10263E, 0x1F3E59,
     0x2B526D, 0x88DCCB},
    // 5: Graphite
    {0x1C1D21, 0x1C1D21, 0x34373D, 0x25272C, 0x34373D, 0xF2F0EA, 0x9C9B96, 0xF2F0EA, 0xF2F0EA, 0x9C9B96,
     0xF2F0EA, 0x2B2D33, 0x34373D, 0x9C9B96, 0x34373D, 0x2B2D33, 0x9C9B96, 0xD9BFDF, 0x1C1D21, 0x303338,
     0x464B53, 0xD9BFDF},
    // 6: Mint
    {0xF3FBFC, 0xF3FBFC, 0xCBE8E6, 0xFFFFFF, 0xBBE5E2, 0x193247, 0x506B79, 0x193247, 0x193247, 0x506B79,
     0x193247, 0xE2F6F5, 0xBBE5E2, 0x506B79, 0xBBE5E2, 0xE2F6F5, 0x506B79, 0x17877F, 0xFFFFFF, 0xCFEBE8,
     0xC8F0ED, 0x17877F},
};

UiPalette uiPalette(UiTheme theme)
{
    const std::size_t idx = static_cast<std::size_t>(theme);
    return kThemePalettes[(idx < kUiThemeCount) ? idx : 0U];
}

UiPalette uiPalette(bool)
{
    return uiPalette(g_activeTheme);
}

std::uint32_t pageAccentHex(ScreenPage, bool)
{
    return uiPalette(g_activeTheme).accentHex;
}

std::uint32_t pageSelectedBgHex(ScreenPage, bool)
{
    return uiPalette(g_activeTheme).selBgHex;
}

int pageDepth(ScreenPage page)
{
    switch (page) {
    case ScreenPage::Status:
    case ScreenPage::MainMenu:
        return 0;
    case ScreenPage::Ip:
    case ScreenPage::CommHub:
    case ScreenPage::ToolHub:
    case ScreenPage::InfoOta:
        return 1;
    case ScreenPage::MediaPreview:
        return 3;
    default:
        return 2;
    }
}

void styleScreen()
{
    if (g_screen == nullptr) {
        return;
    }

    lv_obj_remove_style_all(g_screen);
    lv_obj_set_pos(g_screen, 0, 0);
    lv_obj_set_size(g_screen, kDisplayWidth, kDisplayHeight);
    lv_obj_set_style_bg_color(g_screen, lv_color_hex(uiPalette(g_activeLightTheme).screenBg), 0);
    lv_obj_set_style_bg_opa(g_screen, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_screen, 0, 0);
    lv_obj_set_style_radius(g_screen, 0, 0);
    lv_obj_set_style_pad_all(g_screen, 0, 0);
}

void formatShortBaud(char *buffer, std::size_t size, std::uint32_t baud)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    if ((baud % 1000000U) == 0U) {
        std::snprintf(buffer, size, "%luM", static_cast<unsigned long>(baud / 1000000U));
    } else if ((baud % 1000U) == 0U) {
        std::snprintf(buffer, size, "%luK", static_cast<unsigned long>(baud / 1000U));
    } else {
        std::snprintf(buffer, size, "%lu", static_cast<unsigned long>(baud));
    }
}

void formatCount(char *buffer, std::size_t size, std::uint32_t value)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    if (value >= 1000000U) {
        std::snprintf(buffer,
                      size,
                      "%lu.%luM",
                      static_cast<unsigned long>(value / 1000000U),
                      static_cast<unsigned long>((value % 1000000U) / 100000U));
    } else if (value >= 1000U) {
        std::snprintf(buffer,
                      size,
                      "%lu.%luK",
                      static_cast<unsigned long>(value / 1000U),
                      static_cast<unsigned long>((value % 1000U) / 100U));
    } else {
        std::snprintf(buffer, size, "%lu", static_cast<unsigned long>(value));
    }
}

std::uint32_t ageMsSinceTick(std::uint32_t tick, std::uint32_t now)
{
    if (tick == 0U) {
        return 0U;
    }
    return (now - tick) * portTICK_PERIOD_MS;
}

std::uint32_t ageSignatureBucket(std::uint32_t tick, std::uint32_t now)
{
    if (tick == 0U) {
        return 0U;
    }
    const std::uint32_t ageMs = ageMsSinceTick(tick, now);
    if (ageMs < 1000U) {
        return 1U;
    }
    if (ageMs < 60000U) {
        return 2U + (ageMs / 1000U);
    }
    return 62U + (ageMs / 60000U);
}

void formatAge(char *buffer, std::size_t size, std::uint32_t tick, std::uint32_t now)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    if (tick == 0U) {
        std::snprintf(buffer, size, "-");
        return;
    }
    const std::uint32_t ageMs = ageMsSinceTick(tick, now);
    if (ageMs < 1000U) {
        std::snprintf(buffer, size, "%lums", static_cast<unsigned long>(ageMs));
    } else if (ageMs < 60000U) {
        std::snprintf(buffer, size, "%lus", static_cast<unsigned long>(ageMs / 1000U));
    } else if (ageMs < 3600000U) {
        std::snprintf(buffer, size, "%lum", static_cast<unsigned long>(ageMs / 60000U));
    } else {
        std::snprintf(buffer, size, "%luh", static_cast<unsigned long>(ageMs / 3600000U));
    }
}

void formatShortRate(char *buffer, std::size_t size, std::uint32_t bitrate)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    if (bitrate == 0U) {
        std::snprintf(buffer, size, "-");
    } else if ((bitrate % 1000000U) == 0U) {
        std::snprintf(buffer, size, "%luM", static_cast<unsigned long>(bitrate / 1000000U));
    } else if ((bitrate % 1000U) == 0U) {
        std::snprintf(buffer, size, "%luk", static_cast<unsigned long>(bitrate / 1000U));
    } else {
        std::snprintf(buffer, size, "%lu", static_cast<unsigned long>(bitrate));
    }
}

void formatHomeIp(const char *ip, char *buffer, std::size_t size)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    if (ip == nullptr || ip[0] == '\0') {
        std::snprintf(buffer, size, "0.0.0.0");
        return;
    }
    unsigned a = 0U;
    unsigned b = 0U;
    unsigned c = 0U;
    unsigned d = 0U;
    if (std::sscanf(ip, "%u.%u.%u.%u", &a, &b, &c, &d) == 4) {
        std::snprintf(buffer, size, "%u.%u.%u.%u", a, b, c, d);
        return;
    }
    std::snprintf(buffer, size, "%s", ip);
}

void formatBaudEdit(char *buffer, std::size_t size, std::uint32_t baud, std::uint8_t digit)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    char raw[16]{};
    std::snprintf(raw, sizeof(raw), "%lu", static_cast<unsigned long>(baud));
    const std::size_t len = std::strlen(raw);
    if (len == 0U) {
        buffer[0] = '\0';
        return;
    }
    const std::size_t selected = (digit < len) ? (len - 1U - digit) : 0U;
    std::size_t out = 0U;
    for (std::size_t i = 0U; (i < len) && (out + 1U < size); ++i) {
        if ((i == selected) && (out + 1U < size)) {
            buffer[out++] = '[';
        }
        buffer[out++] = raw[i];
        if ((i == selected) && (out + 1U < size)) {
            buffer[out++] = ']';
        }
    }
    buffer[(out < size) ? out : (size - 1U)] = '\0';
}

void formatBaudStep(char *buffer, std::size_t size, std::uint8_t digit)
{
    std::uint32_t step = 1U;
    while (digit-- > 0U) {
        step *= 10U;
    }
    formatShortBaud(buffer, size, step);
}

std::uint32_t pow10u(std::uint8_t digit)
{
    std::uint32_t value = 1U;
    while (digit-- > 0U) {
        value *= 10U;
    }
    return value;
}

std::uint32_t clampBaud(std::uint32_t baud)
{
    if (baud < 1200U) {
        return 1200U;
    }
    if (baud > 3000000U) {
        return 3000000U;
    }
    return baud;
}

std::uint32_t clampCanRate(std::uint32_t rate, bool dataRate)
{
    const std::uint32_t maxRate = dataRate ? 5000000U : 1000000U;
    if (rate < 10000U) {
        return 10000U;
    }
    if (rate > maxRate) {
        return maxRate;
    }
    return rate;
}

std::uint32_t clampUdpPort(std::uint32_t port)
{
    if (port < 1U) {
        return 1U;
    }
    if (port > 65535U) {
        return 65535U;
    }
    return port;
}

void formatIpEdit(const std::uint8_t (&ip)[4], std::uint8_t octet, char *buffer, std::size_t size)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    char parts[4][8]{};
    for (std::uint8_t i = 0U; i < 4U; ++i) {
        if (i == octet) {
            std::snprintf(parts[i], sizeof(parts[i]), "[%u]", static_cast<unsigned>(ip[i]));
        } else {
            std::snprintf(parts[i], sizeof(parts[i]), "%u", static_cast<unsigned>(ip[i]));
        }
    }
    std::snprintf(buffer, size, "%s.%s.%s.%s", parts[0], parts[1], parts[2], parts[3]);
}

void footerText(const AppState &state, char *buffer, std::size_t size)
{
    if ((buffer == nullptr) || (size == 0U)) {
        return;
    }
    char baud[16]{};
    switch (state.page) {
    case ScreenPage::Status:
        formatShortBaud(baud, sizeof(baud), state.settings.uartBaud);
        std::snprintf(buffer,
                      size,
                      "%s %s  %s  %s",
                      state.staConnected ? "NET" : (state.apStarted ? "AP" : "OFF"),
                      bandShort(state.band),
                      baud,
                      state.canStarted ? "CAN" : "NO CAN");
        break;
    case ScreenPage::Media:
    case ScreenPage::MediaPreview:
        buffer[0] = '\0';
        break;
    case ScreenPage::Style:
        std::snprintf(buffer, size, "A%u B%u", static_cast<unsigned>(state.settings.animation), static_cast<unsigned>(state.settings.brightness));
        break;
    case ScreenPage::Ip:
        std::snprintf(buffer, size, "KEY FIELD  ENTER SAVE");
        break;
    case ScreenPage::Uart:
        formatShortBaud(baud, sizeof(baud), state.settings.uartBaud);
        std::snprintf(buffer, size, "%s %s", baud, uartChannelName(state.settings.uartChannel));
        break;
    case ScreenPage::Can:
        std::snprintf(buffer, size, "%s %s", state.settings.canFdEnabled ? "FD" : "CAN", state.settings.canBitrateSwitch ? "BRS" : "--");
        break;
    case ScreenPage::InfoOta:
        std::snprintf(buffer, size, "OTA MEDIA STYLE");
        break;
    case ScreenPage::AboutInfo:
        std::snprintf(buffer, size, "Rotor-C5  v1.0.0");
        break;
    default:
        std::snprintf(buffer, size, "LONG BACK");
        break;
    }
}

bool mediaPreviewAvailable(MediaPreviewSource source)
{
    const AppState state = copyAppState();
    switch (source) {
    case MediaPreviewSource::BuiltinGif:
        return assetStorageReady() &&
               mediaFileExists(g_bootPreviewActive ? state.settings.bootMediaGifFile : state.settings.viewMediaGifFile);
    case MediaPreviewSource::BuiltinImage:
        return assetStorageReady() &&
               mediaFileExists(g_bootPreviewActive ? state.settings.bootMediaBmpFile : state.settings.viewMediaBmpFile);
    case MediaPreviewSource::UploadedGif:
        return assetStorageReady() &&
               mediaFileExists(g_bootPreviewActive ? state.settings.bootMediaGifFile : state.settings.viewMediaGifFile);
    case MediaPreviewSource::UploadedBmp:
        return assetStorageReady() &&
               mediaFileExists(g_bootPreviewActive ? state.settings.bootMediaBmpFile : state.settings.viewMediaBmpFile);
    case MediaPreviewSource::Auto:
    default:
        return false;
    }
}

const char *mediaGifFileForPreview(const AppState &state)
{
    return g_bootPreviewActive ? state.settings.bootMediaGifFile : state.settings.viewMediaGifFile;
}

const char *mediaBmpFileForPreview(const AppState &state)
{
    return g_bootPreviewActive ? state.settings.bootMediaBmpFile : state.settings.viewMediaBmpFile;
}

MediaPreviewSource resolveAvailableMediaSource(MediaPreviewSource requested)
{
    if (mediaPreviewAvailable(requested)) {
        if (requested == MediaPreviewSource::BuiltinGif) {
            return MediaPreviewSource::UploadedGif;
        }
        if (requested == MediaPreviewSource::BuiltinImage) {
            return MediaPreviewSource::UploadedBmp;
        }
        return requested;
    }
    if (mediaPreviewAvailable(MediaPreviewSource::UploadedBmp)) {
        return MediaPreviewSource::UploadedBmp;
    }
    return MediaPreviewSource::UploadedGif;
}

MediaPreviewSource mediaSourceFromSetting(std::uint8_t value)
{
    switch (value) {
    case 0U:
        return MediaPreviewSource::UploadedGif;
    case 1U:
        return MediaPreviewSource::UploadedBmp;
    case 2U:
        return MediaPreviewSource::UploadedGif;
    case 3U:
        return MediaPreviewSource::UploadedBmp;
    default:
        return MediaPreviewSource::UploadedGif;
    }
}

std::uint8_t mediaSourceToSetting(MediaPreviewSource source)
{
    switch (source) {
    case MediaPreviewSource::BuiltinGif:
        return 2U;
    case MediaPreviewSource::BuiltinImage:
        return 3U;
    case MediaPreviewSource::UploadedGif:
        return 2U;
    case MediaPreviewSource::UploadedBmp:
        return 3U;
    case MediaPreviewSource::Auto:
    default:
        return 2U;
    }
}

const char *mediaSourceName(MediaPreviewSource source)
{
    switch (source) {
    case MediaPreviewSource::BuiltinGif:
        return "FILE GIF";
    case MediaPreviewSource::BuiltinImage:
        return "FILE BMP";
    case MediaPreviewSource::UploadedGif:
        return "UP GIF";
    case MediaPreviewSource::UploadedBmp:
        return "UP BMP";
    case MediaPreviewSource::Auto:
    default:
        return "AUTO";
    }
}

void mediaFileShortLabel(const char *name, char *buffer, std::size_t size)
{
    if (buffer == nullptr || size == 0U) {
        return;
    }
    buffer[0] = '\0';
    if (name == nullptr || name[0] == '\0') {
        return;
    }
    const char *base = std::strrchr(name, '/');
    base = (base == nullptr) ? name : (base + 1);
    const char *dot = std::strrchr(base, '.');
    std::size_t len = (dot != nullptr && dot > base) ? static_cast<std::size_t>(dot - base) : std::strlen(base);
    len = std::min<std::size_t>(len, 8U);
    if (len == 0U) {
        len = std::min<std::size_t>(std::strlen(base), 8U);
    }
    std::memcpy(buffer, base, len);
    buffer[len] = '\0';
}

void mediaSourceLabel(MediaPreviewSource source, const AppState &state, char *buffer, std::size_t size)
{
    if (buffer == nullptr || size == 0U) {
        return;
    }
    switch (source) {
    case MediaPreviewSource::UploadedGif:
        if (mediaFileExists(state.settings.viewMediaGifFile)) {
            mediaFileShortLabel(state.settings.viewMediaGifFile, buffer, size);
        } else {
            std::snprintf(buffer, size, "GIF NONE");
        }
        break;
    case MediaPreviewSource::UploadedBmp:
        if (mediaFileExists(state.settings.viewMediaBmpFile)) {
            mediaFileShortLabel(state.settings.viewMediaBmpFile, buffer, size);
        } else {
            std::snprintf(buffer, size, "BMP NONE");
        }
        break;
    default:
        std::snprintf(buffer, size, "%s", mediaSourceName(source));
        break;
    }
}

void mediaFileSourceLabel(MediaPreviewSource source, const char *gifFile, const char *bmpFile, char *buffer, std::size_t size)
{
    if (buffer == nullptr || size == 0U) {
        return;
    }
    switch (source) {
    case MediaPreviewSource::UploadedGif:
        if (mediaFileExists(gifFile)) {
            mediaFileShortLabel(gifFile, buffer, size);
        } else {
            std::snprintf(buffer, size, "GIF NONE");
        }
        break;
    case MediaPreviewSource::UploadedBmp:
        if (mediaFileExists(bmpFile)) {
            mediaFileShortLabel(bmpFile, buffer, size);
        } else {
            std::snprintf(buffer, size, "BMP NONE");
        }
        break;
    default:
        std::snprintf(buffer, size, "%s", mediaSourceName(source));
        break;
    }
}

MediaPreviewSource mediaDeleteSource(MediaDeleteTarget target)
{
    switch (target) {
    case MediaDeleteTarget::Gif:
        return MediaPreviewSource::UploadedGif;
    case MediaDeleteTarget::Bmp:
        return MediaPreviewSource::UploadedBmp;
    case MediaDeleteTarget::None:
    default:
        return MediaPreviewSource::Auto;
    }
}

MediaDeleteTarget mediaDeleteTargetFromRow(std::uint8_t row)
{
    if (row == 1U) {
        return MediaDeleteTarget::Gif;
    }
    if (row == 2U) {
        return MediaDeleteTarget::Bmp;
    }
    return MediaDeleteTarget::None;
}

bool mediaDeleteTargetExists(MediaDeleteTarget target)
{
    const AppState state = copyAppState();
    switch (target) {
    case MediaDeleteTarget::Gif:
        return mediaFileExists(state.settings.mediaGifFile);
    case MediaDeleteTarget::Bmp:
        return mediaFileExists(state.settings.mediaBmpFile);
    case MediaDeleteTarget::None:
    default:
        return false;
    }
}

bool deleteMediaTarget(MediaDeleteTarget target)
{
    const MediaPreviewSource source = mediaDeleteSource(target);
    const std::uint8_t setting = mediaSourceToSetting(source);
    const AppState current = copyAppState();
    char targetName[kMediaFileNameSize]{};
    if (target == MediaDeleteTarget::Gif) {
        std::snprintf(targetName, sizeof(targetName), "%s", current.settings.mediaGifFile);
    } else if (target == MediaDeleteTarget::Bmp) {
        std::snprintf(targetName, sizeof(targetName), "%s", current.settings.mediaBmpFile);
    }
    bool ok = false;
    switch (target) {
    case MediaDeleteTarget::Gif:
        ok = deleteMediaFile(targetName);
        break;
    case MediaDeleteTarget::Bmp:
        ok = deleteMediaFile(targetName);
        break;
    case MediaDeleteTarget::None:
    default:
        return false;
    }
    if (!ok) {
        return false;
    }

    hideMediaObjects();
    if (g_mediaPreview == source || g_mediaLoadedPreview == source) {
        g_mediaPreview = MediaPreviewSource::UploadedGif;
        g_mediaLoadedPreview = MediaPreviewSource::Auto;
    }
    withAppState([&](AppState &s) {
        bool changed = false;
        const MediaFileKind kind = (target == MediaDeleteTarget::Gif) ? MediaFileKind::Gif : MediaFileKind::Bmp;
        char next[kMediaFileNameSize]{};
        if (firstMediaFile(kind, next, sizeof(next))) {
            if (target == MediaDeleteTarget::Gif) {
                std::snprintf(s.settings.mediaGifFile, sizeof(s.settings.mediaGifFile), "%s", next);
                if (std::strcmp(s.settings.viewMediaGifFile, targetName) == 0) {
                    std::snprintf(s.settings.viewMediaGifFile, sizeof(s.settings.viewMediaGifFile), "%s", next);
                }
                if (std::strcmp(s.settings.bootMediaGifFile, targetName) == 0) {
                    std::snprintf(s.settings.bootMediaGifFile, sizeof(s.settings.bootMediaGifFile), "%s", next);
                }
            } else {
                std::snprintf(s.settings.mediaBmpFile, sizeof(s.settings.mediaBmpFile), "%s", next);
                if (std::strcmp(s.settings.viewMediaBmpFile, targetName) == 0) {
                    std::snprintf(s.settings.viewMediaBmpFile, sizeof(s.settings.viewMediaBmpFile), "%s", next);
                }
                if (std::strcmp(s.settings.bootMediaBmpFile, targetName) == 0) {
                    std::snprintf(s.settings.bootMediaBmpFile, sizeof(s.settings.bootMediaBmpFile), "%s", next);
                }
            }
            changed = true;
        } else {
            if (target == MediaDeleteTarget::Gif) {
                std::snprintf(s.settings.mediaGifFile, sizeof(s.settings.mediaGifFile), "zio.wsa");
                std::snprintf(s.settings.viewMediaGifFile, sizeof(s.settings.viewMediaGifFile), "zio.wsa");
                std::snprintf(s.settings.bootMediaGifFile, sizeof(s.settings.bootMediaGifFile), "zio.wsa");
            } else {
                std::snprintf(s.settings.mediaBmpFile, sizeof(s.settings.mediaBmpFile), "zio.bmp");
                std::snprintf(s.settings.viewMediaBmpFile, sizeof(s.settings.viewMediaBmpFile), "zio.bmp");
                std::snprintf(s.settings.bootMediaBmpFile, sizeof(s.settings.bootMediaBmpFile), "zio.bmp");
            }
            if (s.settings.mediaSource == setting) {
                s.settings.mediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
                changed = true;
            }
            if (s.settings.bootMediaSource == setting) {
                s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
                changed = true;
            }
        }
        if (changed) {
            requestSaveAppSettings();
        }
    });
    return true;
}

void cycleActiveMediaFile(MediaFileKind kind, int direction)
{
    MediaFileInfo files[kMaxMediaFiles]{};
    std::size_t count = 0U;
    if (!listMediaFiles(files, std::size(files), count)) {
        return;
    }
    char current[kMediaFileNameSize]{};
    withAppState([&](AppState &s) {
        std::snprintf(current, sizeof(current), "%s", kind == MediaFileKind::Gif ? s.settings.mediaGifFile : s.settings.mediaBmpFile);
    });
    std::size_t matches[kMaxMediaFiles]{};
    std::size_t matchCount = 0U;
    std::size_t active = 0U;
    for (std::size_t i = 0U; i < count && matchCount < std::size(matches); ++i) {
        if (files[i].kind != kind) {
            continue;
        }
        if (std::strcmp(files[i].name, current) == 0) {
            active = matchCount;
        }
        matches[matchCount++] = i;
    }
    if (matchCount == 0U) {
        return;
    }
    active = (direction >= 0) ? ((active + 1U) % matchCount) : ((active == 0U) ? (matchCount - 1U) : (active - 1U));
    const char *next = files[matches[active]].name;
    withAppState([&](AppState &s) {
        if (kind == MediaFileKind::Gif) {
            std::snprintf(s.settings.mediaGifFile, sizeof(s.settings.mediaGifFile), "%s", next);
            std::snprintf(s.settings.viewMediaGifFile, sizeof(s.settings.viewMediaGifFile), "%s", next);
            s.settings.mediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
        } else {
            std::snprintf(s.settings.mediaBmpFile, sizeof(s.settings.mediaBmpFile), "%s", next);
            std::snprintf(s.settings.viewMediaBmpFile, sizeof(s.settings.viewMediaBmpFile), "%s", next);
            s.settings.mediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedBmp);
        }
        saveAppSettings(s.settings);
    });
    g_mediaPreview = (kind == MediaFileKind::Gif) ? MediaPreviewSource::UploadedGif : MediaPreviewSource::UploadedBmp;
    g_mediaLoadedPreview = MediaPreviewSource::Auto;
}

void cycleViewMediaFile(MediaFileKind kind, int direction)
{
    MediaFileInfo files[kMaxMediaFiles]{};
    std::size_t count = 0U;
    if (!listMediaFiles(files, std::size(files), count)) {
        return;
    }
    char current[kMediaFileNameSize]{};
    withAppState([&](AppState &s) {
        std::snprintf(current,
                      sizeof(current),
                      "%s",
                      kind == MediaFileKind::Gif ? s.settings.viewMediaGifFile : s.settings.viewMediaBmpFile);
    });
    std::size_t matches[kMaxMediaFiles]{};
    std::size_t matchCount = 0U;
    std::size_t active = 0U;
    for (std::size_t i = 0U; i < count && matchCount < std::size(matches); ++i) {
        if (files[i].kind != kind) {
            continue;
        }
        if (std::strcmp(files[i].name, current) == 0) {
            active = matchCount;
        }
        matches[matchCount++] = i;
    }
    if (matchCount == 0U) {
        return;
    }
    active = (direction >= 0) ? ((active + 1U) % matchCount) : ((active == 0U) ? (matchCount - 1U) : (active - 1U));
    const char *next = files[matches[active]].name;
    withAppState([&](AppState &s) {
        if (kind == MediaFileKind::Gif) {
            std::snprintf(s.settings.viewMediaGifFile, sizeof(s.settings.viewMediaGifFile), "%s", next);
            s.settings.mediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
        } else {
            std::snprintf(s.settings.viewMediaBmpFile, sizeof(s.settings.viewMediaBmpFile), "%s", next);
            s.settings.mediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedBmp);
        }
        saveAppSettings(s.settings);
    });
    g_mediaPreview = (kind == MediaFileKind::Gif) ? MediaPreviewSource::UploadedGif : MediaPreviewSource::UploadedBmp;
    g_mediaLoadedPreview = MediaPreviewSource::Auto;
}

void cycleBootMediaFile(MediaFileKind kind, int direction)
{
    MediaFileInfo files[kMaxMediaFiles]{};
    std::size_t count = 0U;
    if (!listMediaFiles(files, std::size(files), count)) {
        return;
    }
    char current[kMediaFileNameSize]{};
    withAppState([&](AppState &s) {
        std::snprintf(current,
                      sizeof(current),
                      "%s",
                      kind == MediaFileKind::Gif ? s.settings.bootMediaGifFile : s.settings.bootMediaBmpFile);
    });
    std::size_t matches[kMaxMediaFiles]{};
    std::size_t matchCount = 0U;
    std::size_t active = 0U;
    for (std::size_t i = 0U; i < count && matchCount < std::size(matches); ++i) {
        if (files[i].kind != kind) {
            continue;
        }
        if (std::strcmp(files[i].name, current) == 0) {
            active = matchCount;
        }
        matches[matchCount++] = i;
    }
    if (matchCount == 0U) {
        return;
    }
    active = (direction >= 0) ? ((active + 1U) % matchCount) : ((active == 0U) ? (matchCount - 1U) : (active - 1U));
    const char *next = files[matches[active]].name;
    withAppState([&](AppState &s) {
        if (kind == MediaFileKind::Gif) {
            std::snprintf(s.settings.bootMediaGifFile, sizeof(s.settings.bootMediaGifFile), "%s", next);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
        } else {
            std::snprintf(s.settings.bootMediaBmpFile, sizeof(s.settings.bootMediaBmpFile), "%s", next);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedBmp);
        }
        saveAppSettings(s.settings);
    });
}

void selectBootMediaFromCurrent()
{
    const AppState current = copyAppState();
    withAppState([&](AppState &s) {
        s.settings.bootMediaEnabled = true;
        const MediaPreviewSource source = mediaSourceFromSetting(current.settings.mediaSource);
        if (source == MediaPreviewSource::UploadedGif && mediaFileExists(current.settings.viewMediaGifFile)) {
            std::snprintf(s.settings.bootMediaGifFile,
                          sizeof(s.settings.bootMediaGifFile),
                          "%s",
                          current.settings.viewMediaGifFile);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
        } else if (source == MediaPreviewSource::UploadedBmp && mediaFileExists(current.settings.viewMediaBmpFile)) {
            std::snprintf(s.settings.bootMediaBmpFile,
                          sizeof(s.settings.bootMediaBmpFile),
                          "%s",
                          current.settings.viewMediaBmpFile);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedBmp);
        } else if (mediaFileExists(current.settings.mediaGifFile)) {
            std::snprintf(s.settings.bootMediaGifFile,
                          sizeof(s.settings.bootMediaGifFile),
                          "%s",
                          current.settings.mediaGifFile);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedGif);
        } else if (mediaFileExists(current.settings.mediaBmpFile)) {
            std::snprintf(s.settings.bootMediaBmpFile,
                          sizeof(s.settings.bootMediaBmpFile),
                          "%s",
                          current.settings.mediaBmpFile);
            s.settings.bootMediaSource = mediaSourceToSetting(MediaPreviewSource::UploadedBmp);
        } else {
            s.settings.bootMediaSource = mediaSourceToSetting(source);
        }
        saveAppSettings(s.settings);
    });
}

void cycleSelectedBootMediaFile()
{
    const AppState current = copyAppState();
    const MediaPreviewSource source = mediaSourceFromSetting(current.settings.bootMediaSource);
    if (source == MediaPreviewSource::UploadedGif) {
        cycleBootMediaFile(MediaFileKind::Gif, 1);
    } else if (source == MediaPreviewSource::UploadedBmp) {
        cycleBootMediaFile(MediaFileKind::Bmp, 1);
    } else {
        selectBootMediaFromCurrent();
    }
}

void saveMediaPreview(MediaPreviewSource source);
MediaPreviewSource nextMediaPreview(MediaPreviewSource source);
MediaPreviewSource previousMediaPreview(MediaPreviewSource source);

/*
 * MEDIA page rows use click for delete confirmation. Rotation on GIF/BMP rows cycles
 * through uploaded files of the same type, which keeps selection possible on the 128x128 screen.
 */
void handleMediaFileRowRotate(std::uint8_t row, int direction)
{
    if (row == 1U) {
        cycleActiveMediaFile(MediaFileKind::Gif, direction);
    } else if (row == 2U) {
        cycleActiveMediaFile(MediaFileKind::Bmp, direction);
    }
}

void saveMediaPreview(MediaPreviewSource source)
{
    withAppState([&](AppState &s) {
        s.settings.mediaSource = mediaSourceToSetting(source);
        if (source == MediaPreviewSource::UploadedGif && !mediaFileExists(s.settings.viewMediaGifFile)) {
            std::snprintf(s.settings.viewMediaGifFile, sizeof(s.settings.viewMediaGifFile), "%s", s.settings.mediaGifFile);
        } else if (source == MediaPreviewSource::UploadedBmp && !mediaFileExists(s.settings.viewMediaBmpFile)) {
            std::snprintf(s.settings.viewMediaBmpFile, sizeof(s.settings.viewMediaBmpFile), "%s", s.settings.mediaBmpFile);
        }
        saveAppSettings(s.settings);
    });
}

MediaPreviewSource nextMediaPreview(MediaPreviewSource source)
{
    constexpr MediaPreviewSource kSources[] = {
        MediaPreviewSource::UploadedGif,
        MediaPreviewSource::UploadedBmp,
    };
    std::size_t index = 0U;
    for (std::size_t i = 0U; i < std::size(kSources); ++i) {
        if (kSources[i] == source) {
            index = i;
            break;
        }
    }
    for (std::size_t tries = 0U; tries < std::size(kSources); ++tries) {
        index = (index + 1U) % std::size(kSources);
        if (mediaPreviewAvailable(kSources[index])) {
            return kSources[index];
        }
    }
    return MediaPreviewSource::UploadedGif;
}

MediaPreviewSource previousMediaPreview(MediaPreviewSource source)
{
    constexpr MediaPreviewSource kSources[] = {
        MediaPreviewSource::UploadedGif,
        MediaPreviewSource::UploadedBmp,
    };
    std::size_t index = 0U;
    for (std::size_t i = 0U; i < std::size(kSources); ++i) {
        if (kSources[i] == source) {
            index = i;
            break;
        }
    }
    for (std::size_t tries = 0U; tries < std::size(kSources); ++tries) {
        index = (index == 0U) ? std::size(kSources) - 1U : index - 1U;
        if (mediaPreviewAvailable(kSources[index])) {
            return kSources[index];
        }
    }
    return MediaPreviewSource::UploadedGif;
}

void applyDisplayBrightness(std::uint8_t percent);

void leaveEditMode()
{
    if (g_editMode == EditMode::Brightness) {
        applyDisplayBrightness(g_origBrightness);
    }
    g_editMode = EditMode::None;
    g_editDigit = 0U;
    g_editOctet = 0U;
}

std::uint32_t nextFromList(std::uint32_t current, int direction, const std::uint32_t *values, std::size_t count)
{
    if (values == nullptr || count == 0U) {
        return current;
    }
    std::size_t index = 0U;
    for (std::size_t i = 0U; i < count; ++i) {
        if (values[i] == current) {
            index = i;
            break;
        }
    }
    if (direction >= 0) {
        index = (index + 1U) % count;
    } else {
        index = (index == 0U) ? count - 1U : index - 1U;
    }
    return values[index];
}

std::uint32_t nextCanNominal(std::uint32_t current, int direction)
{
    constexpr std::uint32_t kValues[] = {125000U, 250000U, 500000U, 1000000U};
    return nextFromList(current, direction, kValues, sizeof(kValues) / sizeof(kValues[0]));
}

std::uint32_t nextCanData(std::uint32_t current, int direction)
{
    constexpr std::uint32_t kValues[] = {1000000U, 2000000U, 5000000U};
    return nextFromList(current, direction, kValues, sizeof(kValues) / sizeof(kValues[0]));
}

std::uint8_t nextAnimationStep(std::uint8_t current, int direction)
{
    const int next = static_cast<int>(current) + ((direction >= 0) ? 5 : -5);
    return static_cast<std::uint8_t>(std::clamp(next, 0, 100));
}

std::uint8_t nextBrightnessStep(std::uint8_t current, int direction)
{
    const int next = static_cast<int>(current) + ((direction >= 0) ? 5 : -5);
    return static_cast<std::uint8_t>(std::clamp(next, 5, 100));
}

void applyDisplayBrightness(std::uint8_t percent)
{
    if (g_appliedBrightness != percent) {
        g_brightnessChanges.fetch_add(1U, std::memory_order_relaxed);
    }
    g_appliedBrightness = percent;
    static bool initialized = false;
    if (!initialized) {
        if (g_lcdBacklightPwm.init(20000U, PwmAlign::Edge) != Status::Ok) {
            g_lcdBacklight.write(percent > 0U);
            return;
        }
        static_cast<void>(g_lcdBacklightPwm.duty(0U, static_cast<float>(percent)));
        static_cast<void>(g_lcdBacklightPwm.output(0U, true));
        static_cast<void>(g_lcdBacklightPwm.start());
        initialized = true;
    }
    static_cast<void>(g_lcdBacklightPwm.duty(0U, static_cast<float>(percent)));
}

void fadeInDisplayBrightness(std::uint8_t target)
{
    if (target == 0U) {
        applyDisplayBrightness(0U);
        return;
    }
    const int start = static_cast<int>(g_appliedBrightness);
    const int end = static_cast<int>(target);
    if (start >= end) {
        applyDisplayBrightness(target);
        return;
    }
    constexpr int kSteps = 6;
    for (int step = 1; step <= kSteps; ++step) {
        const int val = start + ((end - start) * step) / kSteps;
        applyDisplayBrightness(static_cast<std::uint8_t>(val));
        if (step < kSteps) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
}

void adjustStyleValue(int direction)
{
    if (g_menuIndex == 0U) {
        withAppState([&](AppState &s) {
            s.settings.animation = nextAnimationStep(s.settings.animation, direction);
            requestSaveAppSettings();
        });
    } else if (g_menuIndex == 1U) {
        withAppState([&](AppState &s) {
            s.settings.brightness = nextBrightnessStep(s.settings.brightness, direction);
            applyDisplayBrightness(s.settings.brightness);
            requestSaveAppSettings();
        });
    }
}

std::uint32_t listMotionTimeMs(std::uint8_t percent)
{
    switch (percent) {
    case 0U:
        return 0U;
    case 25U:
        return 55U;
    case 50U:
        return 75U;
    case 100U:
        return 120U;
    case 75U:
    default:
        return 95U;
    }
}

const char *shortStatusName(std::int32_t status)
{
    switch (static_cast<Status>(status)) {
    case Status::Ok:
        return "OK";
    case Status::Error:
        return "ERR";
    case Status::Param:
        return "PAR";
    case Status::Timeout:
        return "TO";
    case Status::Busy:
        return "BUSY";
    case Status::Unsupported:
        return "UNS";
    default:
        return "UNK";
    }
}

const char *shortResetReasonName(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON:
        return "PWR";
    case ESP_RST_EXT:
        return "EXT";
    case ESP_RST_SW:
        return "SW";
    case ESP_RST_PANIC:
        return "PANIC";
    case ESP_RST_INT_WDT:
        return "IWDT";
    case ESP_RST_TASK_WDT:
        return "TWDT";
    case ESP_RST_WDT:
        return "WDT";
    case ESP_RST_DEEPSLEEP:
        return "SLEEP";
    case ESP_RST_BROWNOUT:
        return "BROWN";
    case ESP_RST_SDIO:
        return "SDIO";
    case ESP_RST_USB:
        return "USB";
    case ESP_RST_JTAG:
        return "JTAG";
    case ESP_RST_UNKNOWN:
    default:
        return "UNK";
    }
}

void beginBaudEdit(std::uint32_t baud)
{
    g_editMode = EditMode::Baud;
    g_editDigit = 0U;
    g_editBaud = baud;
}

void beginCanRateEdit(EditMode mode, std::uint32_t rate)
{
    g_editMode = mode;
    g_editDigit = 0U;
    g_editCanRate = clampCanRate(rate, mode == EditMode::CanData);
}

void beginIpEdit(EditMode mode, const std::uint8_t (&ip)[4])
{
    g_editMode = mode;
    g_editOctet = 3U;
    std::copy(std::begin(ip), std::end(ip), std::begin(g_editIp));
}

void beginPortEdit(EditMode mode, std::uint16_t port)
{
    g_editMode = mode;
    g_editDigit = 0U;
    g_editPort = clampUdpPort(port);
}

void adjustBaudEdit(int direction)
{
    const std::uint32_t step = pow10u(g_editDigit);
    if (direction >= 0) {
        g_editBaud = clampBaud(g_editBaud + step);
    } else {
        g_editBaud = (g_editBaud > step) ? clampBaud(g_editBaud - step) : 1200U;
    }
}

void adjustCanRateEdit(int direction)
{
    const bool dataRate = (g_editMode == EditMode::CanData);
    const std::uint32_t step = pow10u(g_editDigit);
    if (direction >= 0) {
        g_editCanRate = clampCanRate(g_editCanRate + step, dataRate);
    } else {
        g_editCanRate = (g_editCanRate > step) ? clampCanRate(g_editCanRate - step, dataRate) : 10000U;
    }
}

void adjustPortEdit(int direction)
{
    const std::uint32_t step = pow10u(g_editDigit);
    if (direction >= 0) {
        g_editPort = clampUdpPort(g_editPort + step);
    } else {
        g_editPort = (g_editPort > step) ? clampUdpPort(g_editPort - step) : 1U;
    }
}

void adjustIpEdit(int direction)
{
    std::uint8_t &octet = g_editIp[g_editOctet];
    if (direction >= 0) {
        octet = static_cast<std::uint8_t>((octet >= 255U) ? 0U : octet + 1U);
    } else {
        octet = static_cast<std::uint8_t>((octet == 0U) ? 255U : octet - 1U);
    }
}

void commitEdit()
{
    if (g_editMode == EditMode::Brightness) {
        if (g_editBrightness != g_origBrightness) {
            const std::uint8_t nextBright = g_editBrightness;
            withAppState([nextBright](AppState &s) {
                s.settings.brightness = nextBright;
            });
            requestSaveAppSettings();
        }
        g_origBrightness = g_editBrightness;
        g_editMode = EditMode::None;
        return;
    }
    if (g_editMode == EditMode::Animation) {
        if (g_editAnimation != g_origAnimation) {
            const std::uint8_t nextAnim = g_editAnimation;
            withAppState([nextAnim](AppState &s) {
                s.settings.animation = nextAnim;
            });
            requestSaveAppSettings();
        }
        g_origAnimation = g_editAnimation;
        g_editMode = EditMode::None;
        return;
    }
    if (g_editMode == EditMode::IdleTimeout) {
        if (g_editIdleSec != g_origIdleSec) {
            const std::uint8_t nextIdle = g_editIdleSec;
            withAppState([nextIdle](AppState &s) {
                s.settings.idleTimeoutSec = nextIdle;
            });
            requestSaveAppSettings();
        }
        g_origIdleSec = g_editIdleSec;
        g_editMode = EditMode::None;
        return;
    }
    if (g_editMode == EditMode::Baud) {
        withAppState([](AppState &s) {
            s.settings.uartBaud = g_editBaud;
            requestSaveAppSettings();
        });
        ControlAction action{ControlActionType::ApplyUartBaud, copyAppState().band, copyAppState().settings.wifiMode, g_editBaud};
        enqueueControlAction(action);
    } else if (g_editMode == EditMode::UdpIp) {
        withAppState([](AppState &s) {
            std::copy(std::begin(g_editIp), std::end(g_editIp), std::begin(s.settings.udpRemoteIp));
            requestSaveAppSettings();
        });
        if (g_udpLock != nullptr) {
            xSemaphoreTake(g_udpLock, portMAX_DELAY);
        }
        if (g_udp.isOpen()) {
            g_udp.close();
            static_cast<void>(initUdpBridge());
        }
        if (g_udpLock != nullptr) {
            xSemaphoreGive(g_udpLock);
        }
    } else if (g_editMode == EditMode::UdpLocalPort || g_editMode == EditMode::UdpRemotePort) {
        withAppState([](AppState &s) {
            if (g_editMode == EditMode::UdpLocalPort) {
                s.settings.udpLocalPort = static_cast<std::uint16_t>(g_editPort);
            } else {
                s.settings.udpRemotePort = static_cast<std::uint16_t>(g_editPort);
            }
            requestSaveAppSettings();
        });
        if (g_udpLock != nullptr) {
            xSemaphoreTake(g_udpLock, portMAX_DELAY);
        }
        if (g_udp.isOpen()) {
            g_udp.close();
            static_cast<void>(initUdpBridge());
        }
        if (g_udpLock != nullptr) {
            xSemaphoreGive(g_udpLock);
        }
    } else if (g_editMode == EditMode::ApIp) {
        withAppState([](AppState &s) {
            std::copy(std::begin(g_editIp), std::end(g_editIp), std::begin(s.settings.apIp));
            requestSaveAppSettings();
        });
    } else if (g_editMode == EditMode::CanNominal || g_editMode == EditMode::CanData) {
        withAppState([](AppState &s) {
            if (g_editMode == EditMode::CanNominal) {
                s.settings.canNominalBitrate = g_editCanRate;
            } else {
                s.settings.canDataBitrate = g_editCanRate;
            }
            requestSaveAppSettings();
        });
        ControlAction action{ControlActionType::ApplyCan, copyAppState().band, copyAppState().settings.wifiMode, 0U};
        enqueueControlAction(action);
    }
    leaveEditMode();
}

void pushEvent(UiEvent event)
{
    if (g_uiEvents == nullptr) {
        return;
    }
    if (xQueueSend(g_uiEvents, &event, 0) != pdTRUE) {
        g_queueDrops.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const std::uint32_t depth = static_cast<std::uint32_t>(uxQueueMessagesWaiting(g_uiEvents));
    std::uint32_t peak = g_queuePeak.load(std::memory_order_relaxed);
    while (depth > peak && !g_queuePeak.compare_exchange_weak(peak, depth, std::memory_order_relaxed)) {
    }
}

bool popEvent(UiEvent &event)
{
    return (g_uiEvents != nullptr) && (xQueueReceive(g_uiEvents, &event, 0) == pdTRUE);
}

void enqueueControlAction(const ControlAction &action)
{
    if (g_controlQueue != nullptr) {
        static_cast<void>(xQueueSend(g_controlQueue, &action, 0));
    }
}

std::uint8_t rowCount(ScreenPage page);
const char *rowSuffix(ScreenPage page, std::uint8_t index, EditMode editMode);
const char *rowIcon(ScreenPage page, std::uint8_t index);
void invalidateRowStyle(UiRow &row);
void rebuildUi();
void refreshSelectionOnly();
void bounceSelectionObj(lv_obj_t *obj, int baseY);
void animateObjY(lv_obj_t *obj, int from, int to, std::uint32_t timeMs);
void hideRow(int index);
bool selectableRow(ScreenPage page, std::uint8_t index);

void markUiDirty()
{
    g_uiDirty.store(true);
}

void markSelectionDirty()
{
    g_selectionOnlyDirty = true;
}

bool wifiModeUsesAp(WifiMode mode)
{
    return (mode == WifiMode::Ap) || (mode == WifiMode::ApSta);
}

bool wifiModeUsesSta(WifiMode mode)
{
    return (mode == WifiMode::Sta) || (mode == WifiMode::ApSta);
}

void setLabelTextIfChanged(lv_obj_t *label, const char *text)
{
    if ((label == nullptr) || (text == nullptr)) {
        return;
    }
    const char *current = lv_label_get_text(label);
    if ((current == nullptr) || (std::strcmp(current, text) != 0)) {
        lv_label_set_text(label, text);
    }
}

void setObjPosIfChanged(lv_obj_t *obj, int x, int y)
{
    if (obj == nullptr) {
        return;
    }
    if ((lv_obj_get_x(obj) != x) || (lv_obj_get_y(obj) != y)) {
        lv_obj_set_pos(obj, x, y);
    }
}

void setObjSizeIfChanged(lv_obj_t *obj, int width, int height)
{
    if (obj == nullptr) {
        return;
    }
    if ((lv_obj_get_width(obj) != width) || (lv_obj_get_height(obj) != height)) {
        lv_obj_set_size(obj, width, height);
    }
}

void setObjHiddenIfChanged(lv_obj_t *obj, bool hidden)
{
    if (obj == nullptr) {
        return;
    }
    if (lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN) == hidden) {
        return;
    }
    if (hidden) {
        lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
    }
}

void styleHomeNetIndicator(lv_obj_t *label, bool active, bool hidden)
{
    if (label == nullptr) {
        return;
    }
    setObjHiddenIfChanged(label, hidden);
    if (hidden) {
        return;
    }
    if (active != lv_obj_has_state(label, LV_STATE_CHECKED)) {
        if (active) lv_obj_add_state(label, LV_STATE_CHECKED);
        else lv_obj_remove_state(label, LV_STATE_CHECKED);
    }
}

void updateHomeNetIndicators(const AppState &state)
{
    const bool onHome = state.page == ScreenPage::Status;
    const bool apExpected = wifiModeUsesAp(state.settings.wifiMode) || state.apStarted || (state.apClients > 0);
    const bool staExpected = wifiModeUsesSta(state.settings.wifiMode) || state.staConnected;
    const bool apConnected = state.apStarted && (state.apClients > 0);
    const bool staConnected = state.staConnected;

    styleHomeNetIndicator(g_apIndicator, apConnected, !onHome || !apExpected);
    styleHomeNetIndicator(g_staIndicator, staConnected, !onHome || !staExpected);
}

void setLabelFontIfChanged(lv_obj_t *label, const lv_font_t *&cache, const lv_font_t *font)
{
    if ((label == nullptr) || (font == nullptr) || (cache == font)) {
        return;
    }
    lv_obj_set_style_text_font(label, font, 0);
    cache = font;
}

template <std::size_t N>
void setRowLabelText(lv_obj_t *label, char (&buffer)[N], const char *text, bool force = false)
{
    if (label == nullptr) {
        return;
    }
    const char *safeText = (text != nullptr) ? text : "";
    char clipped[N]{};
    std::snprintf(clipped, sizeof(clipped), "%s", safeText);
    if (!force && (std::strcmp(buffer, clipped) == 0)) {
        return;
    }
    std::memcpy(buffer, clipped, sizeof(buffer));
    // Row buffers live as long as their labels. Reuse them for changing telemetry.
    lv_label_set_text_static(label, buffer);
}

bool textIsBackRow(const char *title)
{
    return (std::strcmp(title, "BACK") == 0) || (std::strcmp(title, "OK") == 0);
}

const char *navRight()
{
    return LV_SYMBOL_RIGHT;
}

const char *navLeft()
{
    return LV_SYMBOL_LEFT;
}

const char *rowSuffix(ScreenPage page, std::uint8_t index, EditMode editMode)
{
    if (editMode != EditMode::None) {
        if (page == ScreenPage::Uart && index == 2U) {
            return navRight();
        }
        if (page == ScreenPage::Ip && index == 2U) {
            return navRight();
        }
        if (page == ScreenPage::Can && index == 2U) {
            return navRight();
        }
        return "";
    }
    switch (page) {
    case ScreenPage::Status:
        return "";
    case ScreenPage::Wifi:
        return (index == rowCount(page) - 1U) ? navLeft() : ((index < 2U) ? navRight() : "");
    case ScreenPage::Uart:
        if (index == 1U) {
            return navRight();
        }
        if (index == 2U) {
            return navRight();
        }
        return (index == rowCount(page) - 1U) ? navLeft() : "";
    case ScreenPage::Data:
        return (index == 1U) ? navLeft() : navRight();
    case ScreenPage::Ip:
        return (index == rowCount(page) - 1U) ? navLeft() : navRight();
    case ScreenPage::Can:
        if (index == rowCount(page) - 1U) {
            return navLeft();
        }
        if (index <= 3U) {
            const AppState state = copyAppState();
            if (!state.settings.canFdEnabled && ((index == 1U) || (index == 3U))) {
                return "";
            }
            return navRight();
        }
        return "";
    case ScreenPage::Pinout:
        return (index == 5U) ? navLeft() : navRight();
    case ScreenPage::CommHub:
    case ScreenPage::ToolHub:
    case ScreenPage::InfoOta:
        return (index == rowCount(page) - 1U) ? navLeft() : navRight();
    case ScreenPage::Style:
        if (index < 2U) {
            return "";
        }
        return (index == rowCount(page) - 1U) ? navLeft() : navRight();
    case ScreenPage::Media:
        if (index == 1U || index == 2U) {
            return ">";
        }
        if (index == 4U) {
            return ">";
        }
        return (index == rowCount(page) - 1U) ? navLeft() : navRight();
    case ScreenPage::Ota:
    case ScreenPage::AboutInfo:
        return (index == rowCount(page) - 1U) ? navLeft() : "";
    default:
        return "";
    }
}

const char *rowIcon(ScreenPage page, std::uint8_t index)
{
    if (page != ScreenPage::Status) {
        return "";
    }
    switch (index) {
    case 0U:
        return LV_SYMBOL_WIFI;
    case 1U:
        return LV_SYMBOL_SHUFFLE;
    case 2U:
        return LV_SYMBOL_IMAGE;
    case 3U:
        return LV_SYMBOL_SETTINGS;
    default:
        return "";
    }
}

std::uint8_t visibleWindowRows(ScreenPage page)
{
    return std::min<std::uint8_t>(rowCount(page), page == ScreenPage::Ip ? 3U : 4U);
}

std::uint8_t windowStartIndex(ScreenPage page)
{
    const std::uint8_t count = rowCount(page);
    const std::uint8_t visible = visibleWindowRows(page);
    if (count <= visible || visible == 0U) {
        return 0U;
    }
    const int centered = static_cast<int>(g_menuIndex) - static_cast<int>(visible / 2U);
    const std::uint8_t start = static_cast<std::uint8_t>(std::max(0, centered));
    const std::uint8_t maxStart = static_cast<std::uint8_t>(count - visible);
    return (start > maxStart) ? maxStart : start;
}

int ipPanelYForSlot(int slot)
{
    return 24 + (slot * 31);
}

int selectionYForPage(ScreenPage page, std::uint8_t index, std::uint8_t start)
{
    const int slot = static_cast<int>(index) - static_cast<int>(start);
    if (slot < 0) {
        return (g_lastMoveDirection >= 0) ? 122 : 17;
    }
    switch (page) {
    case ScreenPage::Status:
    case ScreenPage::CommHub:
    case ScreenPage::ToolHub:
    case ScreenPage::InfoOta:
    case ScreenPage::Ota:
    case ScreenPage::AboutInfo:
    case ScreenPage::Style:
        return kHomeRowY + slot * kHomeRowStepY;
    case ScreenPage::Ip:
        return ipPanelYForSlot(slot);
    default:
        return kBodyY + slot * kMenuRowStep;
    }
}

void mixSignature(std::uint32_t &sig, std::uint32_t value)
{
    sig ^= value + 0x9E3779B9U + (sig << 6U) + (sig >> 2U);
}

void mixSignatureText(std::uint32_t &sig, const char *text)
{
    if (text == nullptr) {
        return;
    }
    while (*text != '\0') {
        mixSignature(sig, static_cast<std::uint8_t>(*text++));
    }
}

void mixSignatureIp(std::uint32_t &sig, const std::uint8_t (&ip)[4])
{
    for (std::uint8_t octet : ip) {
        mixSignature(sig, octet);
    }
}

void mixOtaSignature(std::uint32_t &sig)
{
    const OtaStatus ota = g_ota.status();
    mixSignature(sig, ota.running ? 1U : 0U);
    mixSignature(sig, ota.updateReady ? 1U : 0U);
    mixSignature(sig, ota.failed ? 1U : 0U);
    mixSignature(sig, ota.receivedBytes);
    mixSignature(sig, ota.totalBytes);
    mixSignatureText(sig, ota.runningPartition);
    mixSignatureText(sig, ota.updatePartition);
    mixSignatureText(sig, ota.message);
}

std::uint32_t storageSignatureValue()
{
    const std::int64_t nowUs = esp_timer_get_time();
    if ((g_storageSignatureLastUs != 0) && ((nowUs - g_storageSignatureLastUs) < 1000000LL)) {
        return g_storageSignatureValue;
    }

    std::size_t storageTotal = 0U;
    std::size_t storageUsed = 0U;
    const bool storageOk = mediaStorageInfo(storageTotal, storageUsed);
    std::uint32_t sig = storageOk ? 1U : 0U;
    mixSignature(sig, static_cast<std::uint32_t>(storageUsed / 1024U));
    g_storageSignatureValue = sig;
    g_storageSignatureLastUs = nowUs;
    return g_storageSignatureValue;
}

std::uint32_t statusSignature(const AppState &state)
{
    std::uint32_t sig = 0U;
    mixSignature(sig, static_cast<std::uint32_t>(state.page));

    switch (state.page) {
    case ScreenPage::Status:
        mixSignature(sig, static_cast<std::uint32_t>(state.band));
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.wifiMode));
        mixSignature(sig, state.apStarted ? 1U : 0U);
        mixSignature(sig, state.staConnected ? 1U : 0U);
        mixSignature(sig, static_cast<std::uint32_t>(std::max(0, state.apClients)));
        mixSignature(sig, state.settings.canFdEnabled ? 1U : 0U);
        mixSignature(sig, state.settings.canBitrateSwitch ? 1U : 0U);
        mixSignature(sig, state.canStarted ? 1U : 0U);
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.dataMode));
        mixSignature(sig, state.uartPhysicalRxBytes);
        mixSignature(sig, state.uart1PhysicalRxBytes);
        mixSignature(sig, state.uart2PhysicalRxBytes);
        mixSignature(sig, state.uartRxBytes);
        mixSignature(sig, state.uartTxBytes);
        mixSignature(sig, state.canRxFrames);
        mixSignature(sig, state.canTxFrames);
        mixSignatureText(sig, state.ip);
        break;
    case ScreenPage::Wifi:
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.wifiMode));
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.wifiBand));
        mixSignature(sig, state.wifiStarted ? 1U : 0U);
        mixSignature(sig, state.apStarted ? 1U : 0U);
        mixSignature(sig, state.staConnected ? 1U : 0U);
        mixSignature(sig, static_cast<std::uint32_t>(std::max(0, state.apClients)));
        mixSignatureText(sig, state.settings.wifiSsid);
        break;
    case ScreenPage::Uart:
        mixSignature(sig, ageSignatureBucket(state.lastUartTick, xTaskGetTickCount()));
        mixSignature(sig, state.settings.uartBaud);
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.uartChannel));
        mixSignature(sig, state.uartPhysicalRxBytes);
        mixSignature(sig, state.uartRxBytes);
        mixSignature(sig, state.uartTxBytes);
        mixSignature(sig, state.uartRxPackets);
        mixSignature(sig, state.uartTxPackets);
        mixSignature(sig, state.uartStm32Frames);
        mixSignature(sig, state.uartStm32PhaseA);
        mixSignature(sig, state.uartStm32PhaseB);
        mixSignature(sig, state.uartStm32PhaseC);
        mixSignature(sig, state.uartStm32LastValid ? 1U : 0U);
        mixSignature(sig, state.uartA55aFrames);
        mixSignature(sig, state.uartRawPackets);
        mixSignature(sig, state.uartTextFrames);
        mixSignature(sig, state.uartG431StatusFrames);
        mixSignature(sig, state.uartG431CanFrames);
        mixSignature(sig, state.uartG431CanStatusValid ? 1U : 0U);
        mixSignature(sig, state.uartG431CanRxFrames);
        mixSignature(sig, state.uartG431CanTxFrames);
        mixSignature(sig, state.uartG431CanErrors);
        mixSignature(sig, state.uartG431CanRxBytes);
        mixSignature(sig, state.uartG431CanTxBytes);
        mixSignature(sig, state.uartG431CanRxFdFrames);
        mixSignature(sig, state.uartG431CanTxFdFrames);
        mixSignature(sig, state.uartG431CanLastId);
        mixSignature(sig, state.uartG431CanLastDlc);
        mixSignature(sig, state.uartG431CanLastLen);
        mixSignature(sig, state.uartG431CanFilterStart);
        mixSignature(sig, state.uartG431CanFilterEnd);
        mixSignature(sig, state.uartG431CanFilterDrops);
        mixSignature(sig, state.uartG431CanFilterLastId);
        mixSignature(sig, state.uartG431CanFilterLastLen);
        mixSignature(sig, state.uartG431CanTxQueue);
        mixSignature(sig, state.uartG431CanTxQueueDrops);
        mixSignature(sig, state.uartG431CanFilterExt ? 1U : 0U);
        mixSignature(sig, state.uartG431CanHwFilter ? 1U : 0U);
        mixSignatureText(sig, state.uartG431CanBus);
        mixSignatureText(sig, state.uartG431CanFilter);
        mixSignatureText(sig, state.uartG431CanLastFlags);
        mixSignatureText(sig, state.uartG431CanLastData);
        mixSignature(sig, state.uartSyncDrops);
        mixSignature(sig, state.uartParseErrors);
        mixSignature(sig, state.uartReadErrors);
        mixSignature(sig, state.uart1ReadErrors);
        mixSignature(sig, state.uart2ReadErrors);
        mixSignature(sig, state.uartWriteErrors);
        mixSignature(sig, state.uartHwFrameErrors);
        mixSignature(sig, state.uartHwParityErrors);
        mixSignature(sig, state.uartHwFifoOverflows);
        mixSignature(sig, state.uartHwBufferFull);
        mixSignature(sig, static_cast<std::uint32_t>(state.uartLastInitStatus));
        mixSignature(sig, static_cast<std::uint32_t>(state.uartLastReadStatus));
        mixSignature(sig, static_cast<std::uint32_t>(state.uartLastWriteStatus));
        mixSignatureText(sig, state.uartPreview);
        mixSignatureText(sig, state.lastUartTextType);
        break;
    case ScreenPage::Data:
        mixSignature(sig, static_cast<std::uint32_t>(state.settings.dataMode));
        break;
    case ScreenPage::Ip:
        mixSignatureIp(sig, state.settings.udpRemoteIp);
        mixSignatureIp(sig, state.settings.apIp);
        mixSignature(sig, state.settings.udpLocalPort);
        mixSignature(sig, state.settings.udpRemotePort);
        break;
    case ScreenPage::Can:
        mixSignature(sig, ageSignatureBucket(state.lastCanTick, xTaskGetTickCount()));
        mixSignature(sig, state.settings.canFdEnabled ? 1U : 0U);
        mixSignature(sig, state.settings.canBitrateSwitch ? 1U : 0U);
        mixSignature(sig, state.settings.canNominalBitrate);
        mixSignature(sig, state.settings.canDataBitrate);
        mixSignature(sig, state.settings.canFilterEnabled ? 1U : 0U);
        mixSignature(sig, state.settings.canFilterExt ? 1U : 0U);
        mixSignature(sig, state.settings.canFilterStart);
        mixSignature(sig, state.settings.canFilterEnd);
        mixSignature(sig, state.canRxFrames);
        mixSignature(sig, state.canTxFrames);
        mixSignature(sig, state.canRxBytes);
        mixSignature(sig, state.canTxBytes);
        mixSignature(sig, state.canRxFdFrames);
        mixSignature(sig, state.canTxFdFrames);
        mixSignature(sig, state.canFeatures);
        mixSignature(sig, state.canRxErrors);
        mixSignature(sig, state.canTxErrors);
        mixSignature(sig, static_cast<std::uint32_t>(state.canLastInitStatus));
        mixSignature(sig, static_cast<std::uint32_t>(state.canLastReadStatus));
        mixSignature(sig, static_cast<std::uint32_t>(state.canLastWriteStatus));
        mixSignature(sig, state.canLastValid ? 1U : 0U);
        mixSignature(sig, state.canLastId);
        mixSignature(sig, state.canLastDlc);
        mixSignature(sig, state.canLastPayloadBytes);
        mixSignature(sig, state.canLastTx ? 1U : 0U);
        mixSignature(sig, state.canLastExtended ? 1U : 0U);
        mixSignature(sig, state.canLastRemote ? 1U : 0U);
        mixSignature(sig, state.canLastFd ? 1U : 0U);
        mixSignature(sig, state.canLastBrs ? 1U : 0U);
        for (std::uint8_t i = 0U; i < std::min<std::uint8_t>(state.canLastPayloadBytes, 4U); ++i) {
            mixSignature(sig, state.canLastData[i]);
        }
        mixSignatureText(sig, state.lastCan);
        break;
    case ScreenPage::InfoOta:
        mixSignature(sig, state.otaStarted ? 1U : 0U);
        mixSignature(sig, state.settings.animation);
        mixSignature(sig, state.settings.brightness);
        break;
    case ScreenPage::Ota:
        mixSignature(sig, state.otaStarted ? 1U : 0U);
        mixOtaSignature(sig);
        break;
    case ScreenPage::Media:
    case ScreenPage::MediaPreview:
        mixSignature(sig, state.settings.mediaSource);
        mixSignature(sig, state.settings.bootMediaEnabled ? 1U : 0U);
        mixSignature(sig, state.settings.bootMediaSource);
        mixSignature(sig, static_cast<std::uint32_t>(g_mediaDeleteTarget));
        mixSignatureText(sig, state.settings.viewMediaGifFile);
        mixSignatureText(sig, state.settings.viewMediaBmpFile);
        mixSignatureText(sig, state.settings.mediaGifFile);
        mixSignatureText(sig, state.settings.mediaBmpFile);
        mixSignatureText(sig, state.settings.bootMediaGifFile);
        mixSignatureText(sig, state.settings.bootMediaBmpFile);
        mixSignature(sig, storageSignatureValue());
        break;
    case ScreenPage::AboutInfo:
        mixSignature(sig, state.otaStarted ? 1U : 0U);
        mixSignature(sig, static_cast<std::uint32_t>(esp_timer_get_time() / 1000000LL));
        mixSignature(sig, storageSignatureValue());
        mixSignature(sig, state.uiFramesPerSec);
        mixSignature(sig, state.uiHandlerAvgUs);
        mixSignature(sig, state.uiSlowFramesPerSec);
        mixSignature(sig, state.uiTickLastMs);
        mixSignature(sig, state.uiTickClampFramesPerSec);
        mixSignature(sig, state.uiLateFramesPerSec);
        mixSignature(sig, state.uiLateMaxMs);
        mixSignature(sig, state.uiHeapFreeBytes);
        mixSignature(sig, state.uiHeapMinFreeBytes);
        mixSignature(sig, state.uiLvglFreePct);
        mixSignature(sig, state.uiTaskStackMinWords);
        mixSignatureText(sig, state.ip);
        break;
    case ScreenPage::Style:
        mixSignature(sig, state.settings.animation);
        mixSignature(sig, state.settings.brightness);
        break;
    case ScreenPage::Pinout:
    default:
        break;
    }
    return sig;
}

void layoutRow(int index, int x, int y, int width, int height)
{
    if ((index < 0) || (index >= kVisibleRows) || (g_rows[index].box == nullptr)) {
        return;
    }
    auto &row = g_rows[index];
    const bool layoutChanged =
        (row.baseX != x) || (row.baseY != y) || (row.width != width) || (row.height != height);
    if (!layoutChanged) {
        return;
    }
    row.baseX = x;
    row.baseY = y;
    row.width = width;
    row.height = height;
    setObjPosIfChanged(row.box, x, y);
    setObjSizeIfChanged(row.box, width, height);
    setObjPosIfChanged(row.accentLine, 0, 0);
    setObjSizeIfChanged(row.accentLine, 0, 0);
    if (row.iconGlyph != nullptr) {
        setObjPosIfChanged(row.iconGlyph, 4, 3);
        setObjSizeIfChanged(row.iconGlyph, 18, 12);
        setLabelFontIfChanged(row.iconGlyph, row.iconFont, &lv_font_montserrat_10);
        lv_obj_set_style_text_align(row.iconGlyph, LV_TEXT_ALIGN_CENTER, 0);
    }
    const int textY = std::max(1, (height - 16) / 2);
    setObjPosIfChanged(row.title, 6, textY);
    setObjSizeIfChanged(row.title, 48, 16);
    setLabelFontIfChanged(row.title, row.titleFont, &lv_font_montserrat_14);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    setObjPosIfChanged(row.value, 54, textY);
    setObjSizeIfChanged(row.value, width - 60, 16);
    if (row.suffix != nullptr) {
        setObjPosIfChanged(row.suffix, width - 17, textY);
        setObjSizeIfChanged(row.suffix, 13, 16);
        setLabelFontIfChanged(row.suffix, row.suffixFont, &lv_font_montserrat_14);
        lv_obj_set_style_text_align(row.suffix, LV_TEXT_ALIGN_RIGHT, 0);
    }
    setLabelFontIfChanged(row.value, row.valueFont, &lv_font_montserrat_14);
    lv_obj_set_style_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_RIGHT, 0);
    row.selected = false;
    invalidateRowStyle(row);
}

void layoutPageRows(ScreenPage page)
{
    if (page == ScreenPage::Status) {
        return;
    }
    for (int i = 0; i < kVisibleRows; ++i) {
        layoutRow(i, kBodyX, kBodyY + i * kMenuRowStep, kBodyW, kMenuRowHeight);
    }
}

void updateSplitLine(bool visible)
{
    if (g_splitLine == nullptr) {
        return;
    }
    setObjHiddenIfChanged(g_splitLine, !visible);
}

void updateScrollIndicator(ScreenPage page)
{
    if ((g_scrollTrack == nullptr) || (g_scrollThumb == nullptr)) {
        return;
    }

    const std::uint8_t count = rowCount(page);
    const std::uint8_t visible = visibleWindowRows(page);
    if ((count <= visible) || (visible == 0U) || (page == ScreenPage::MediaPreview) || (g_editMode != EditMode::None)) {
        setObjHiddenIfChanged(g_scrollTrack, true);
        setObjHiddenIfChanged(g_scrollThumb, true);
        return;
    }

    const bool wasHidden = lv_obj_has_flag(g_scrollTrack, LV_OBJ_FLAG_HIDDEN) ||
                           lv_obj_has_flag(g_scrollThumb, LV_OBJ_FLAG_HIDDEN);
    const std::uint8_t start = windowStartIndex(page);
    const std::uint8_t maxStart = static_cast<std::uint8_t>(count - visible);
    const int thumbH = std::max(18, (kScrollTrackH * static_cast<int>(visible)) / static_cast<int>(count));
    const int travel = std::max(0, kScrollTrackH - thumbH);
    const int thumbY = kScrollTrackY + ((maxStart == 0U) ? 0 : ((travel * static_cast<int>(start)) / static_cast<int>(maxStart)));

    setObjHiddenIfChanged(g_scrollTrack, false);
    setObjHiddenIfChanged(g_scrollThumb, false);
    setObjPosIfChanged(g_scrollThumb, kScrollTrackX, wasHidden ? thumbY : lv_obj_get_y(g_scrollThumb));
    setObjSizeIfChanged(g_scrollThumb, 2, thumbH);
    animateObjY(g_scrollThumb, lv_obj_get_y(g_scrollThumb), thumbY, (!wasHidden && copyAppState().settings.animation > 0U) ? 120U : 0U);
    if (wasHidden) {
        lv_obj_move_foreground(g_scrollTrack);
        lv_obj_move_foreground(g_scrollThumb);
    }
}

void animateObjY(lv_obj_t *obj, int from, int to, std::uint32_t timeMs)
{
    if (obj == nullptr) {
        return;
    }
    if (timeMs == 0U || from == to) {
        lv_anim_delete(obj, nullptr);
        lv_obj_set_y(obj, to);
        return;
    }
    lv_anim_t anim;
    lv_anim_delete(obj, nullptr);
    lv_anim_init(&anim);
    lv_anim_set_var(&anim, obj);
    lv_anim_set_values(&anim, from, to);
    lv_anim_set_time(&anim, timeMs);
    lv_anim_set_path_cb(&anim, lv_anim_path_ease_out);
    lv_anim_set_exec_cb(&anim, [](void *target, int32_t value) {
        lv_obj_set_y(static_cast<lv_obj_t *>(target), value);
    });
    lv_anim_start(&anim);
}

int32_t springSelectionPath(const lv_anim_t *anim)
{
    if ((anim == nullptr) || (anim->duration <= 0)) {
        return anim == nullptr ? 0 : anim->end_value;
    }
    const double t = std::clamp(static_cast<double>(anim->act_time) / static_cast<double>(anim->duration), 0.0, 1.0);
    constexpr double damping = 0.34;
    constexpr double frequency = 15.0;
    const double damped = frequency * std::sqrt(1.0 - damping * damping);
    const double response =
        1.0 - std::exp(-damping * frequency * t) *
                  (std::cos(damped * t) + (damping / std::sqrt(1.0 - damping * damping)) * std::sin(damped * t));
    return anim->start_value + static_cast<int32_t>(std::lround((anim->end_value - anim->start_value) * response));
}

void animateObjYSpring(lv_obj_t *obj, int from, int to, std::uint32_t timeMs)
{
    if (obj == nullptr) {
        return;
    }
    if (timeMs == 0U || from == to) {
        lv_anim_delete(obj, nullptr);
        lv_obj_set_y(obj, to);
        return;
    }
    lv_anim_t anim;
    lv_anim_delete(obj, nullptr);
    lv_anim_init(&anim);
    lv_anim_set_var(&anim, obj);
    lv_anim_set_values(&anim, from, to);
    lv_anim_set_time(&anim, timeMs);
    lv_anim_set_path_cb(&anim, springSelectionPath);
    lv_anim_set_exec_cb(&anim, [](void *target, int32_t value) {
        lv_obj_set_y(static_cast<lv_obj_t *>(target), value);
    });
    lv_anim_start(&anim);
}

void moveFocusPill(int x, int y, int w, int h, bool animate)
{
    if (g_focusPill == nullptr) {
        return;
    }
    const bool wasHidden = lv_obj_has_flag(g_focusPill, LV_OBJ_FLAG_HIDDEN);
    const bool editActive = (g_editMode != EditMode::None);
    const auto pal = uiPalette(g_activeTheme);
    lv_obj_set_style_radius(g_focusPill, 7, 0);
    lv_obj_set_style_bg_opa(g_focusPill, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(g_focusPill, lv_color_hex(pal.selBgHex), 0);
    lv_obj_set_style_border_width(g_focusPill, editActive ? 1 : 0, 0);
    lv_obj_set_style_border_color(g_focusPill, lv_color_hex(pal.accentHex), 0);
    setObjHiddenIfChanged(g_focusPill, false);
    lv_obj_move_background(g_focusPill);
    setObjSizeIfChanged(g_focusPill, w, h);
    if (lv_obj_get_x(g_focusPill) != x) {
        lv_obj_set_x(g_focusPill, x);
    }
    const int curY = lv_obj_get_y(g_focusPill);
    const std::int64_t nowUs = esp_timer_get_time();
    const bool fastTurn = (g_lastMoveUs > 0) && ((nowUs - g_lastMoveUs) < 120000LL);
    g_lastMoveUs = nowUs;
    const bool canAnim = animate && !wasHidden && !fastTurn && (copyAppState().settings.animation > 0U);
    if (canAnim && curY != y) {
        if (g_focusAnimTargetY == y) {
            return;
        }
        g_focusAnimTargetY = y;
        lv_anim_delete(g_focusPill, nullptr);
        lv_anim_t anim;
        lv_anim_init(&anim);
        lv_anim_set_var(&anim, g_focusPill);
        lv_anim_set_values(&anim, curY, y);
        lv_anim_set_duration(&anim, 55U);
        lv_anim_set_path_cb(&anim, lv_anim_path_ease_out);
        lv_anim_set_exec_cb(&anim, [](void *obj, std::int32_t v) { lv_obj_set_y(static_cast<lv_obj_t *>(obj), v); });
        lv_anim_start(&anim);
    } else {
        g_focusAnimTargetY = -1;
        lv_anim_delete(g_focusPill, nullptr);
        if (curY != y) {
            lv_obj_set_y(g_focusPill, y);
        }
    }
}

void bounceSelectionObj(lv_obj_t *obj, int baseY)
{
    if (obj == nullptr) {
        return;
    }
    // Keep text rows rock-steady so characters never shear during SPI flush;
    // only g_focusPill glides smoothly between rows.
    lv_anim_delete(obj, nullptr);
    if (lv_obj_get_y(obj) != baseY) {
        lv_obj_set_y(obj, baseY);
    }
}

void animateListMotion(int)
{
    for (auto &row : g_rows) {
        if (row.box != nullptr) {
            lv_anim_delete(row.box, nullptr);
            if (lv_obj_get_y(row.box) != row.baseY) {
                lv_obj_set_y(row.box, row.baseY);
            }
        }
    }
}

void animateRowSelect(UiRow &row, bool selected)
{
    if ((row.box == nullptr) || (row.selected == selected)) {
        return;
    }
    const AppState state = copyAppState();
    row.selected = selected;
    lv_obj_set_y(row.box, row.baseY);
    if (!selected || state.page == ScreenPage::Ip || state.settings.animation == 0U) {
        lv_anim_delete(row.box, nullptr);
        lv_obj_set_x(row.box, row.baseX);
        return;
    }
    bounceSelectionObj(row.box, row.baseY);
}

void moveRowForegroundOnNewSelection(UiRow &, bool)
{
}

void invalidateRowStyle(UiRow &row)
{
    row.styleValid = false;
}

void applyRowChrome(UiRow &row, bool selected, bool homeRow)
{
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr)) {
        return;
    }
    const bool editActive = (g_editMode != EditMode::None);
    if (row.styleValid && row.styleSelected == selected && row.styleHomeRow == homeRow &&
        row.styleLight == g_activeLightTheme && row.styleEdit == editActive && row.stylePage == g_activeThemePage) {
        return;
    }

    const auto pal = uiPalette(g_activeLightTheme);
    const std::uint32_t accentHex = pageAccentHex(g_activeThemePage, g_activeLightTheme);
    const std::uint32_t selBgHex = pageSelectedBgHex(g_activeThemePage, g_activeLightTheme);
    const std::uint32_t alertRed = g_activeLightTheme ? 0xDC2626U : 0xEF4444U;
    const lv_color_t bg = lv_color_hex(pal.cardBg);
    const lv_color_t selectedBg = lv_color_hex(selBgHex);
    const lv_color_t titleFg = lv_color_hex(selected ? pal.rowSelTitleFg : pal.rowTitleFg);
    const lv_color_t valFg = lv_color_hex(selected ? pal.rowSelValFg : pal.rowValFg);
    lv_obj_set_style_bg_color(row.box, selected ? selectedBg : bg, 0);
    lv_obj_set_style_bg_grad_color(row.box, selected ? selectedBg : bg, 0);
    lv_obj_set_style_bg_grad_dir(row.box, LV_GRAD_DIR_NONE, 0);
    lv_obj_set_style_bg_opa(row.box, editActive ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_radius(row.box, 7, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex((selected && editActive) ? alertRed : pal.cardBorder), 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(row.box, editActive ? (selected ? 2 : 1) : 0, 0);
    lv_obj_set_style_outline_width(row.box, 0, 0);
    lv_obj_set_style_shadow_width(row.box, 0, 0);
    lv_obj_set_style_shadow_ofs_x(row.box, 0, 0);
    lv_obj_set_style_shadow_ofs_y(row.box, 0, 0);
    lv_obj_set_style_shadow_color(row.box, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(row.box, LV_OPA_TRANSP, 0);
    if (row.iconGlyph != nullptr) {
        lv_obj_set_style_text_color(row.iconGlyph, titleFg, 0);
    }
    lv_obj_set_style_text_color(row.title, titleFg, 0);
    lv_obj_set_style_text_color(row.value, valFg, 0);
    if (row.suffix != nullptr) {
        lv_obj_set_style_text_color(row.suffix, lv_color_hex(accentHex), 0);
    }
    if (row.accentLine != nullptr && !lv_obj_has_flag(row.accentLine, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_set_style_bg_color(row.accentLine, lv_color_hex(accentHex), 0);
    }
    row.styleValid = true;
    row.styleSelected = selected;
    row.styleHomeRow = homeRow;
    row.styleLight = g_activeLightTheme;
    row.styleEdit = editActive;
    row.stylePage = g_activeThemePage;
}

void createRow(int index)
{
    if ((index < 0) || (index >= kVisibleRows)) {
        return;
    }
    if (g_rows[index].box != nullptr) {
        return;
    }
    const int rowX = kBodyX + 1;
    const int rowY = 18 + index * (kRowHeight + kRowGap);
    auto &item = g_rows[index];
    item.baseX = rowX;
    item.baseY = rowY;
    item.width = kCardW;
    item.height = kRowHeight;
    g_rows[index].box = lv_obj_create(g_panel != nullptr ? g_panel : g_screen);
    lv_obj_remove_style_all(g_rows[index].box);
    lv_obj_clear_flag(g_rows[index].box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_rows[index].box, rowX, rowY);
    lv_obj_set_size(g_rows[index].box, kCardW - 2, kRowHeight);
    lv_obj_set_style_radius(g_rows[index].box, 3, 0);
    lv_obj_set_style_border_width(g_rows[index].box, 1, 0);
    lv_obj_set_style_border_opa(g_rows[index].box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(g_rows[index].box, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(g_rows[index].box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_grad_color(g_rows[index].box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_grad_dir(g_rows[index].box, LV_GRAD_DIR_NONE, 0);
    lv_obj_set_style_bg_opa(g_rows[index].box, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(g_rows[index].box, 0, 0);
    lv_obj_set_style_outline_width(g_rows[index].box, 0, 0);
    lv_obj_set_style_pad_all(g_rows[index].box, 0, 0);

    g_rows[index].accentLine = lv_obj_create(g_rows[index].box);
    lv_obj_remove_style_all(g_rows[index].accentLine);
    lv_obj_clear_flag(g_rows[index].accentLine, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_rows[index].accentLine, 0, 0);
    lv_obj_set_size(g_rows[index].accentLine, 0, 0);
    lv_obj_set_style_bg_color(g_rows[index].accentLine, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_bg_opa(g_rows[index].accentLine, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_rows[index].accentLine, 0, 0);
    lv_obj_add_flag(g_rows[index].accentLine, LV_OBJ_FLAG_HIDDEN);

    g_rows[index].iconGlyph = lv_label_create(g_rows[index].box);
    lv_obj_remove_style_all(g_rows[index].iconGlyph);
    lv_obj_set_pos(g_rows[index].iconGlyph, 4, 3);
    lv_obj_set_size(g_rows[index].iconGlyph, 18, 12);
    lv_obj_set_style_text_font(g_rows[index].iconGlyph, &lv_font_montserrat_10, 0);
    item.iconFont = &lv_font_montserrat_10;
    lv_obj_set_style_text_color(g_rows[index].iconGlyph, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_text_align(g_rows[index].iconGlyph, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_rows[index].iconGlyph, LV_LABEL_LONG_CLIP);
    setRowLabelText(g_rows[index].iconGlyph, item.iconText, "", true);

    g_rows[index].title = lv_label_create(g_rows[index].box);
    lv_obj_remove_style_all(g_rows[index].title);
    lv_obj_set_pos(g_rows[index].title, 20, 1);
    lv_obj_set_size(g_rows[index].title, 20, 10);
    lv_obj_set_style_text_font(g_rows[index].title, &lv_font_montserrat_10, 0);
    item.titleFont = &lv_font_montserrat_10;
    lv_obj_set_style_text_color(g_rows[index].title, lv_color_hex(0x05080C), 0);
    lv_label_set_long_mode(g_rows[index].title, LV_LABEL_LONG_CLIP);
    setRowLabelText(g_rows[index].title, item.titleText, "", true);

    g_rows[index].value = lv_label_create(g_rows[index].box);
    lv_obj_remove_style_all(g_rows[index].value);
    lv_obj_set_pos(g_rows[index].value, 42, 1);
    lv_obj_set_size(g_rows[index].value, kCardW - 48, 11);
    lv_obj_set_style_text_font(g_rows[index].value, &lv_font_montserrat_10, 0);
    item.valueFont = &lv_font_montserrat_10;
    lv_obj_set_style_text_color(g_rows[index].value, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_text_align(g_rows[index].value, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(g_rows[index].value, LV_LABEL_LONG_CLIP);
    setRowLabelText(g_rows[index].value, item.valueText, "", true);

    g_rows[index].suffix = lv_label_create(g_rows[index].box);
    lv_obj_remove_style_all(g_rows[index].suffix);
    lv_obj_set_pos(g_rows[index].suffix, kCardW - 17, 1);
    lv_obj_set_size(g_rows[index].suffix, 13, 11);
    lv_obj_set_style_text_font(g_rows[index].suffix, &lv_font_montserrat_10, 0);
    item.suffixFont = &lv_font_montserrat_10;
    lv_obj_set_style_text_color(g_rows[index].suffix, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_text_align(g_rows[index].suffix, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(g_rows[index].suffix, LV_LABEL_LONG_CLIP);
    setRowLabelText(g_rows[index].suffix, item.suffixText, "", true);
}

void ensureRows()
{
    for (int i = 0; i < kVisibleRows; ++i) {
        createRow(i);
    }
}

void createHomeRow(int index)
{
    if ((index < 0) || (index >= static_cast<int>(g_homeRows.size())) || (g_panel == nullptr)) {
        return;
    }
    auto &row = g_homeRows[static_cast<std::size_t>(index)];
    if (row.box != nullptr) {
        return;
    }

    row.box = lv_obj_create(g_panel);
    lv_obj_remove_style_all(row.box);
    lv_obj_clear_flag(row.box, LV_OBJ_FLAG_SCROLLABLE);
    const int rowY = kHomeRowY + index * kHomeRowStepY;
    setObjPosIfChanged(row.box, kHomeRowX, rowY);
    setObjSizeIfChanged(row.box, kHomeRowW, kHomeRowH);
    lv_obj_set_style_radius(row.box, 8, 0);
    lv_obj_set_style_border_width(row.box, 1, 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(row.box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(row.box, 0, 0);
    lv_obj_add_flag(row.box, LV_OBJ_FLAG_HIDDEN);

    row.icon = lv_label_create(row.box);
    lv_obj_remove_style_all(row.icon);
    lv_obj_set_pos(row.icon, kHomeIconX, kHomeIconY);
    lv_obj_set_size(row.icon, kHomeIconW, 14);
    lv_obj_set_style_text_font(row.icon, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.icon, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(row.icon, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.icon, "");

    row.title = lv_label_create(row.box);
    lv_obj_remove_style_all(row.title);
    lv_obj_set_pos(row.title, kHomeTitleX, kHomeTitleY);
    lv_obj_set_size(row.title, kHomeTitleW, 14);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(row.title, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.title, "");

    row.value = lv_label_create(row.box);
    lv_obj_remove_style_all(row.value);
    lv_obj_set_pos(row.value, kHomeValueX, kHomeValueY);
    lv_obj_set_size(row.value, kHomeValueW, 12);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.value, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.value, "");
}

void ensureHomeRows()
{
    for (int i = 0; i < static_cast<int>(g_homeRows.size()); ++i) {
        createHomeRow(i);
    }
}

void hideHomeRows()
{
    for (auto &row : g_homeRows) {
        if (row.box != nullptr) {
            lv_anim_delete(row.box, nullptr);
            setObjHiddenIfChanged(row.box, true);
            row.selected = false;
            row.styled = false;
        }
    }
}

void applyHomeRowChrome(HomeRow &row, bool selected)
{
    if ((row.box == nullptr) || (row.icon == nullptr) || (row.title == nullptr) || (row.value == nullptr)) {
        return;
    }
    if (row.styled && row.selected == selected) return;
    row.styled = true;
    const lv_color_t bg = lv_color_hex(selected ? 0x162A45 : 0x111A28);
    const lv_color_t fg = lv_color_hex(selected ? 0xFFFFFF : 0xCBD5E1);
    lv_obj_set_style_bg_color(row.box, bg, 0);
    lv_obj_set_style_bg_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(row.box, selected ? 2 : 0, 0);
    lv_obj_set_style_radius(row.box, 6, 0);
    lv_obj_set_style_text_color(row.icon, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_text_color(row.title, fg, 0);
    lv_obj_set_style_text_color(row.value, selected ? lv_color_hex(0xE2E8F0) : lv_color_hex(0x94A3B8), 0);
    row.selected = selected;
}

void setHomeRow(int slot, const char *text, bool selected, int logicalIndex)
{
    if ((slot < 0) || (slot >= static_cast<int>(g_homeRows.size()))) {
        return;
    }
    auto &row = g_homeRows[static_cast<std::size_t>(slot)];
    if ((row.box == nullptr) || (row.icon == nullptr) || (row.title == nullptr) || (row.value == nullptr)) {
        return;
    }

    char title[24]{};
    char value[40]{};
    const char *sep = std::strchr(text, '|');
    if (sep != nullptr) {
        const std::size_t first = std::min<std::size_t>(static_cast<std::size_t>(sep - text), 22U);
        std::memcpy(title, text, first);
        title[first] = '\0';
        std::snprintf(value, sizeof(value), "%s", sep + 1);
    } else {
        std::snprintf(title, sizeof(title), "%s", text);
        value[0] = '\0';
    }

    const bool ipRow = (logicalIndex == 1);

    const char *icon = rowIcon(ScreenPage::Status, static_cast<std::uint8_t>(logicalIndex));
    const int rowY = 22 + slot * 26;
    const bool wasSelected = row.selected;
    setObjSizeIfChanged(row.box, kHomeRowW, 23);
    if (!wasSelected || !selected) setObjPosIfChanged(row.box, kHomeRowX, rowY);
    if (!row.styled || row.ipLayout != ipRow) {
        // An IPv4 address fits without a marquee if the IP row omits its icon.
        setObjHiddenIfChanged(row.icon, ipRow);
        setObjPosIfChanged(row.title, ipRow ? 6 : kHomeTitleX, kHomeTitleY);
        setObjSizeIfChanged(row.title, ipRow ? 16 : kHomeTitleW, 14);
        setObjPosIfChanged(row.value, ipRow ? 23 : kHomeValueX, kHomeValueY);
        setObjSizeIfChanged(row.value, ipRow ? 94 : kHomeValueW, 12);
        row.ipLayout = ipRow;
    }
    setObjHiddenIfChanged(row.box, false);
    setRowLabelText(row.icon, row.iconText, icon);
    setRowLabelText(row.title, row.titleText, title);
    setRowLabelText(row.value, row.valueText, value);
    applyHomeRowChrome(row, selected);
    if (selected && (g_forceSelectionBounce || !wasSelected)) {
        bounceSelectionObj(row.box, rowY);
    } else if (wasSelected && !selected) {
        lv_anim_delete(row.box, nullptr);
    }
}

void createIpRow(int index)
{
    if ((index < 0) || (index >= static_cast<int>(g_ipRows.size())) || (g_panel == nullptr)) {
        return;
    }
    auto &row = g_ipRows[static_cast<std::size_t>(index)];
    if (row.box != nullptr) {
        return;
    }

    row.box = lv_obj_create(g_panel);
    lv_obj_remove_style_all(row.box);
    lv_obj_clear_flag(row.box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_radius(row.box, 8, 0);
    lv_obj_set_style_border_width(row.box, 1, 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(row.box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(row.box, 0, 0);
    lv_obj_add_flag(row.box, LV_OBJ_FLAG_HIDDEN);

    row.title = lv_label_create(row.box);
    lv_obj_remove_style_all(row.title);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(row.title, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.title, "");

    row.value = lv_label_create(row.box);
    lv_obj_remove_style_all(row.value);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(row.value, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.value, "");

    row.suffix = lv_label_create(row.box);
    lv_obj_remove_style_all(row.suffix);
    lv_obj_set_style_text_font(row.suffix, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.suffix, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.suffix, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.suffix, "");
}

void ensureIpRows()
{
    for (int i = 0; i < static_cast<int>(g_ipRows.size()); ++i) {
        createIpRow(i);
    }
}

void hideIpRows()
{
    for (auto &row : g_ipRows) {
        if (row.box != nullptr) {
            lv_anim_delete(row.box, nullptr);
            setObjHiddenIfChanged(row.box, true);
            row.selected = false;
            row.styled = false;
        }
    }
}

void applyIpRowChrome(IpRow &row, bool selected)
{
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr) || (row.suffix == nullptr)) {
        return;
    }
    const bool editActive = (g_editMode != EditMode::None);
    if (row.styled && row.selected == selected && row.styleLight == g_activeLightTheme &&
        row.styleEdit == editActive && row.stylePage == g_activeThemePage) return;
    row.styled = true;
    const auto pal = uiPalette(g_activeLightTheme);
    const std::uint32_t accentHex = pageAccentHex(g_activeThemePage, g_activeLightTheme);
    const std::uint32_t selBgHex = pageSelectedBgHex(g_activeThemePage, g_activeLightTheme);
    const std::uint32_t alertRed = g_activeLightTheme ? 0xDC2626U : 0xEF4444U;
    const lv_color_t bg = lv_color_hex(selected ? selBgHex : pal.cardBg);
    const lv_color_t titleFg = lv_color_hex(selected ? pal.rowSelTitleFg : pal.rowTitleFg);
    const lv_color_t valFg = lv_color_hex(selected ? pal.rowSelValFg : pal.rowValFg);
    const bool showRowChrome = selected && editActive;
    lv_obj_set_style_bg_color(row.box, bg, 0);
    lv_obj_set_style_bg_opa(row.box, showRowChrome ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(showRowChrome ? pal.accentHex : pal.cardBorder), 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(row.box, showRowChrome ? 1 : 0, 0);
    lv_obj_set_style_radius(row.box, 7, 0);
    lv_obj_set_style_text_color(row.title, titleFg, 0);
    lv_obj_set_style_text_color(row.value, valFg, 0);
    lv_obj_set_style_text_color(row.suffix, lv_color_hex(accentHex), 0);
    row.selected = selected;
    row.styleLight = g_activeLightTheme;
    row.styleEdit = editActive;
    row.stylePage = g_activeThemePage;
}

void setIpPanelRow(int slot, const char *title, const char *value, bool selected, bool editing, bool showSuffix)
{
    if ((slot < 0) || (slot >= 3)) {
        return;
    }
    auto &row = g_ipRows[static_cast<std::size_t>(slot)];
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr) || (row.suffix == nullptr)) {
        return;
    }
    const int y = ipPanelYForSlot(slot);
    lv_obj_set_pos(row.box, kIpRowX, y);
    lv_obj_set_size(row.box, kIpRowW, 28);
    lv_obj_set_pos(row.title, 7, 1);
    lv_obj_set_size(row.title, 46, 12);
    lv_obj_set_pos(row.value, 7, 14);
    lv_obj_set_size(row.value, kIpRowW - (showSuffix ? 27 : 14), 13);
    lv_obj_set_pos(row.suffix, kIpRowW - 18, 8);
    lv_obj_set_size(row.suffix, 13, 13);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_LEFT, 0);
    setObjHiddenIfChanged(row.box, false);
    setObjHiddenIfChanged(row.suffix, !showSuffix);
    setRowLabelText(row.title, row.titleText, title);
    setRowLabelText(row.value, row.valueText, value);
    setRowLabelText(row.suffix, row.suffixText, showSuffix ? navRight() : "");
    applyIpRowChrome(row, selected);
    if (selected && g_forceSelectionBounce && !editing) {
        bounceSelectionObj(row.box, y);
    }
}

void createFixedRow(int index)
{
    if ((index < 0) || (index >= static_cast<int>(g_fixedRows.size())) || (g_panel == nullptr)) {
        return;
    }
    auto &row = g_fixedRows[static_cast<std::size_t>(index)];
    if (row.box != nullptr) {
        return;
    }

    row.box = lv_obj_create(g_panel);
    lv_obj_remove_style_all(row.box);
    lv_obj_clear_flag(row.box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_radius(row.box, 8, 0);
    lv_obj_set_style_border_width(row.box, 1, 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(row.box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(row.box, 0, 0);
    lv_obj_add_flag(row.box, LV_OBJ_FLAG_HIDDEN);

    row.title = lv_label_create(row.box);
    lv_obj_remove_style_all(row.title);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(row.title, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.title, "");

    row.value = lv_label_create(row.box);
    lv_obj_remove_style_all(row.value);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.value, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.value, "");

    row.suffix = lv_label_create(row.box);
    lv_obj_remove_style_all(row.suffix);
    lv_obj_set_style_text_font(row.suffix, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.suffix, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.suffix, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.suffix, "");
}

void ensureFixedRows()
{
    for (int i = 0; i < static_cast<int>(g_fixedRows.size()); ++i) {
        createFixedRow(i);
    }
}

void hideFixedRows()
{
    for (auto &row : g_fixedRows) {
        if (row.box != nullptr) {
            lv_anim_delete(row.box, nullptr);
            setObjHiddenIfChanged(row.box, true);
            row.selected = false;
            row.styled = false;
        }
    }
}

void setFixedRow(int slot, const char *title, const char *value, bool selected, const char *suffix = "")
{
    if ((slot < 0) || (slot >= static_cast<int>(g_fixedRows.size()))) {
        return;
    }
    auto &row = g_fixedRows[static_cast<std::size_t>(slot)];
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr) || (row.suffix == nullptr)) {
        return;
    }
    const int y = kHomeRowY + slot * kHomeRowStepY;
    const bool hasSuffix = (suffix != nullptr) && (suffix[0] != '\0');
    lv_obj_set_pos(row.box, kHomeRowX, y);
    lv_obj_set_size(row.box, kHomeRowW, kHomeRowH);
    const std::size_t titleLen = (title != nullptr) ? std::strlen(title) : 0U;
    const int titleW = std::clamp<int>(static_cast<int>(titleLen) * 8 + 4, 28, 42);
    const int valueX = 5 + titleW + 2;
    const int rightEdge = hasSuffix ? (kHomeRowW - 16) : (kHomeRowW - 6);
    const int valueW = std::max(24, rightEdge - valueX);
    lv_obj_set_pos(row.title, 5, 5);
    lv_obj_set_size(row.title, titleW, 14);
    lv_obj_set_pos(row.value, valueX, 5);
    lv_obj_set_size(row.value, valueW, 14);
    lv_obj_set_pos(row.suffix, kHomeRowW - 14, 5);
    lv_obj_set_size(row.suffix, 12, 14);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_font(row.suffix, &lv_font_montserrat_12, 0);
    lv_label_set_long_mode(row.value, LV_LABEL_LONG_CLIP);
    setObjHiddenIfChanged(row.box, false);
    setObjHiddenIfChanged(row.suffix, !hasSuffix);
    setRowLabelText(row.title, row.titleText, title);
    setRowLabelText(row.value, row.valueText, value);
    setRowLabelText(row.suffix, row.suffixText, hasSuffix ? suffix : "");
    applyIpRowChrome(row, selected);
    if (selected && g_forceSelectionBounce) {
        bounceSelectionObj(row.box, y);
    }
}

void hidePinoutDiagram()
{
    for (auto *group : g_pinGroups) {
        if (group != nullptr) {
            setObjHiddenIfChanged(group, true);
        }
    }
    for (auto &rules : g_pinRules) {
        for (auto *rule : rules) {
            if (rule != nullptr) {
                setObjHiddenIfChanged(rule, true);
            }
        }
    }
}

void stylePinLabel(lv_obj_t *label, const char *text)
{
    lv_obj_remove_style_all(label);
    lv_obj_set_style_text_color(label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_line_space(label, 0, 0);
    lv_obj_set_style_pad_all(label, 0, 0);
    lv_obj_set_style_transform_rotation(label, 0, 0);
    lv_obj_set_style_transform_pivot_x(label, 0, 0);
    lv_obj_set_style_transform_pivot_y(label, 0, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
    lv_label_set_text(label, text);
}

void ensurePinoutDiagram()
{
    if (g_panel == nullptr) {
        return;
    }
    const char *labels[4][4] = {
        {"TX1", "RX1", "GND", "5V"},
        {"TX0", "RX0", "GND", "5V"},
        {"C\nL", "C\nH", "G", "5\nV"},
        {"CANL", "CANH", "", ""},
    };
    for (std::size_t group = 0U; group < g_pinGroups.size(); ++group) {
        if (g_pinGroups[group] == nullptr) {
            g_pinGroups[group] = lv_obj_create(g_panel);
            lv_obj_remove_style_all(g_pinGroups[group]);
            lv_obj_clear_flag(g_pinGroups[group], LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_style_bg_opa(g_pinGroups[group], LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(g_pinGroups[group], 1, 0);
            lv_obj_set_style_radius(g_pinGroups[group], 7, 0);
            lv_obj_set_style_pad_all(g_pinGroups[group], 0, 0);
            for (std::size_t i = 0U; i < g_pinLabels[group].size(); ++i) {
                g_pinLabels[group][i] = lv_label_create(g_pinGroups[group]);
                stylePinLabel(g_pinLabels[group][i], labels[group][i]);
                if (group == 3U) {
                    lv_obj_set_style_text_font(g_pinLabels[group][i], &lv_font_montserrat_12, 0);
                }
            }
            for (std::size_t i = 0U; i < g_pinRules[group].size(); ++i) {
                g_pinRules[group][i] = lv_obj_create(g_pinGroups[group]);
                lv_obj_remove_style_all(g_pinRules[group][i]);
                lv_obj_set_style_bg_opa(g_pinRules[group][i], LV_OPA_COVER, 0);
            }
        }
    }
}

void setPinGroup(std::size_t group, int x, int y, int w, int h, bool horizontal)
{
    if (group >= g_pinGroups.size() || g_pinGroups[group] == nullptr) {
        return;
    }
    const bool light = g_activeLightTheme;
    const auto pal = uiPalette(light);
    const std::uint32_t cardBgHex = pal.cardBg;
    const std::uint32_t borderHex = light ? 0x404040U : 0x525252U;
    const std::uint32_t ruleHex = light ? 0xD4D4D4U : 0x2E2E2EU;

    lv_obj_set_style_radius(g_pinGroups[group], 6, 0);
    lv_obj_set_style_bg_color(g_pinGroups[group], lv_color_hex(cardBgHex), 0);
    lv_obj_set_style_border_color(g_pinGroups[group], lv_color_hex(borderHex), 0);
    lv_obj_set_pos(g_pinGroups[group], x, y);
    lv_obj_set_size(g_pinGroups[group], w, h);
    setObjHiddenIfChanged(g_pinGroups[group], false);
    lv_obj_move_foreground(g_pinGroups[group]);
    const int activeCount = (group == 3U) ? 2 : 4;
    for (int i = 0; i < 3; ++i) {
        auto *rule = g_pinRules[group][static_cast<std::size_t>(i)];
        if (rule == nullptr) {
            continue;
        }
        lv_obj_set_style_bg_color(rule, lv_color_hex(ruleHex), 0);
        const bool visible = i < (activeCount - 1);
        setObjHiddenIfChanged(rule, !visible);
        if (!visible) {
            continue;
        }
        if (horizontal) {
            const int cellW = (w - 2) / activeCount;
            const int rx = 1 + (i + 1) * cellW;
            lv_obj_set_pos(rule, rx, 1);
            lv_obj_set_size(rule, 1, h - 2);
        } else {
            const int cellH = (h - 2) / activeCount;
            const int ry = 1 + (i + 1) * cellH;
            lv_obj_set_pos(rule, 1, ry);
            lv_obj_set_size(rule, w - 2, 1);
        }
        lv_obj_move_foreground(rule);
    }
    for (int i = 0; i < 4; ++i) {
        auto *label = g_pinLabels[group][static_cast<std::size_t>(i)];
        if (label == nullptr) {
            continue;
        }
        const bool visible = i < activeCount;
        setObjHiddenIfChanged(label, !visible);
        if (!visible) {
            continue;
        }
        const char *txt = lv_label_get_text(label);
        const bool isPower = (txt != nullptr) && (std::strstr(txt, "5") != nullptr);
        const bool isGnd = (txt != nullptr) && (txt[0] == 'G');
        const std::uint32_t fgHex = isPower ? (light ? 0xDC2626U : 0xEF4444U)
                                            : (isGnd ? pal.subFg : pal.titleFg);
        lv_obj_set_style_text_color(label, lv_color_hex(fgHex), 0);
        lv_obj_set_style_transform_rotation(label, 0, 0);
        lv_obj_set_style_transform_pivot_x(label, 0, 0);
        lv_obj_set_style_transform_pivot_y(label, 0, 0);
        if (horizontal) {
            const int cellW = (w - 2) / activeCount;
            lv_obj_set_pos(label, 1 + i * cellW, 10);
            lv_obj_set_size(label, cellW, 30);
        } else {
            const int cellH = (h - 2) / activeCount;
            if (activeCount == 2) {
                lv_obj_set_pos(label, 2, 5 + i * cellH);
                lv_obj_set_size(label, w - 4, 14);
            } else {
                lv_obj_set_pos(label, 2, 1 + i * cellH);
                lv_obj_set_size(label, w - 4, cellH);
            }
        }
        lv_obj_move_foreground(label);
    }
}

void createUartEditRow(int index)
{
    if ((index < 0) || (index >= static_cast<int>(g_uartEditRows.size())) || (g_panel == nullptr)) {
        return;
    }
    auto &row = g_uartEditRows[static_cast<std::size_t>(index)];
    if (row.box != nullptr) {
        return;
    }
    row.box = lv_obj_create(g_panel);
    lv_obj_remove_style_all(row.box);
    lv_obj_clear_flag(row.box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_radius(row.box, 8, 0);
    lv_obj_set_style_border_width(row.box, 1, 0);
    lv_obj_set_style_border_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(row.box, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_color(row.box, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(row.box, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(row.box, 0, 0);
    lv_obj_add_flag(row.box, LV_OBJ_FLAG_HIDDEN);

    row.title = lv_label_create(row.box);
    lv_obj_remove_style_all(row.title);
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.title, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(row.title, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.title, "");

    row.value = lv_label_create(row.box);
    lv_obj_remove_style_all(row.value);
    lv_obj_set_style_text_font(row.value, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.value, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.value, "");

    row.suffix = lv_label_create(row.box);
    lv_obj_remove_style_all(row.suffix);
    lv_obj_set_style_text_font(row.suffix, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(row.suffix, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(row.suffix, LV_LABEL_LONG_CLIP);
    lv_label_set_text(row.suffix, "");
}

void ensureUartEditRows()
{
    for (int i = 0; i < static_cast<int>(g_uartEditRows.size()); ++i) {
        createUartEditRow(i);
    }
}

void hideUartEditRows()
{
    for (auto &row : g_uartEditRows) {
        if (row.box != nullptr) {
            lv_anim_delete(row.box, nullptr);
            setObjHiddenIfChanged(row.box, true);
            row.selected = false;
            row.styled = false;
        }
    }
}

void setUartEditRow(int index, int y, int h, const char *title, const char *value, bool selected)
{
    if ((index < 0) || (index >= static_cast<int>(g_uartEditRows.size()))) {
        return;
    }
    auto &row = g_uartEditRows[static_cast<std::size_t>(index)];
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr) || (row.suffix == nullptr)) {
        return;
    }
    lv_obj_set_pos(row.box, kBodyX, y);
    lv_obj_set_size(row.box, kBodyW, h);
    const bool canRateTitle = (value != nullptr) &&
        ((std::strcmp(value, "NOM RATE") == 0) || (std::strcmp(value, "DATA RATE") == 0));
    const bool modifyTitle = (title != nullptr) && (std::strcmp(title, "MODIFY") == 0);
    const int titleW = modifyTitle ? 55 : (canRateTitle ? 32 : ((index == 2) ? 34 : 44));
    const int valueX = modifyTitle ? 62 : (canRateTitle ? 38 : ((index == 2) ? 42 : 52));
    lv_obj_set_pos(row.title, 8, std::max(3, (h - 13) / 2));
    lv_obj_set_size(row.title, titleW, 13);
    lv_obj_set_pos(row.value, valueX, std::max(3, (h - 13) / 2));
    lv_obj_set_size(row.value, kBodyW - valueX - 8, 13);
    lv_obj_set_pos(row.suffix, 0, 0);
    lv_obj_set_size(row.suffix, 0, 0);
    setObjHiddenIfChanged(row.box, false);
    setObjHiddenIfChanged(row.suffix, true);
    setRowLabelText(row.title, row.titleText, title);
    setRowLabelText(row.value, row.valueText, value);
    setRowLabelText(row.suffix, row.suffixText, "");
    lv_obj_set_style_text_font(row.title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_font(row.value, canRateTitle ? &lv_font_montserrat_10 : &lv_font_montserrat_12, 0);
    applyIpRowChrome(row, selected);
}

void setUartEditValueRow(const char *value, bool selected)
{
    auto &row = g_uartEditRows[1];
    if ((row.box == nullptr) || (row.title == nullptr) || (row.value == nullptr) || (row.suffix == nullptr)) {
        return;
    }
    lv_obj_set_pos(row.box, kBodyX, 51);
    lv_obj_set_size(row.box, kBodyW, 38);
    lv_obj_set_pos(row.title, 0, 0);
    lv_obj_set_size(row.title, 0, 0);
    lv_obj_set_pos(row.value, 6, 12);
    lv_obj_set_size(row.value, kBodyW - 12, 14);
    lv_obj_set_pos(row.suffix, 0, 0);
    lv_obj_set_size(row.suffix, 0, 0);
    setObjHiddenIfChanged(row.box, false);
    setObjHiddenIfChanged(row.suffix, true);
    setRowLabelText(row.title, row.titleText, "");
    setRowLabelText(row.value, row.valueText, value);
    setRowLabelText(row.suffix, row.suffixText, "");
    lv_obj_set_style_text_align(row.value, LV_TEXT_ALIGN_CENTER, 0);
    applyIpRowChrome(row, selected);
}

void hideRow(int index)
{
    if ((index < 0) || (index >= kVisibleRows) || (g_rows[index].box == nullptr) ||
        lv_obj_has_flag(g_rows[index].box, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    lv_anim_delete(g_rows[index].box, nullptr);
    lv_obj_set_pos(g_rows[index].box, g_rows[index].baseX, g_rows[index].baseY);
    setObjHiddenIfChanged(g_rows[index].box, true);
    g_rows[index].selected = false;
    g_rows[index].accent = false;
    invalidateRowStyle(g_rows[index]);
}

void ensureMediaDeleteModal()
{
    if (g_mediaDeleteModal != nullptr || g_panel == nullptr) {
        return;
    }
    g_mediaDeleteModal = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_mediaDeleteModal);
    lv_obj_clear_flag(g_mediaDeleteModal, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_mediaDeleteModal, 8, 31);
    lv_obj_set_size(g_mediaDeleteModal, 112, 66);
    lv_obj_set_style_radius(g_mediaDeleteModal, 5, 0);
    lv_obj_set_style_bg_color(g_mediaDeleteModal, lv_color_hex(0x101820), 0);
    lv_obj_set_style_bg_opa(g_mediaDeleteModal, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_mediaDeleteModal, 1, 0);
    lv_obj_set_style_border_color(g_mediaDeleteModal, lv_color_hex(0x57D6FF), 0);
    lv_obj_set_style_border_opa(g_mediaDeleteModal, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(g_mediaDeleteModal, 0, 0);
    lv_obj_add_flag(g_mediaDeleteModal, LV_OBJ_FLAG_HIDDEN);

    g_mediaDeleteTitle = lv_label_create(g_mediaDeleteModal);
    lv_obj_remove_style_all(g_mediaDeleteTitle);
    lv_obj_set_pos(g_mediaDeleteTitle, 5, 6);
    lv_obj_set_size(g_mediaDeleteTitle, 102, 16);
    lv_obj_set_style_text_font(g_mediaDeleteTitle, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(g_mediaDeleteTitle, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_align(g_mediaDeleteTitle, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(g_mediaDeleteTitle, LV_LABEL_LONG_CLIP);

    g_mediaDeleteOk = lv_label_create(g_mediaDeleteModal);
    g_mediaDeleteCancel = lv_label_create(g_mediaDeleteModal);
    lv_obj_t *buttons[] = {g_mediaDeleteOk, g_mediaDeleteCancel};
    for (lv_obj_t *button : buttons) {
        lv_obj_remove_style_all(button);
        lv_obj_set_size(button, 48, 21);
        lv_obj_set_style_radius(button, 3, 0);
        lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
        lv_obj_set_style_text_font(button, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_align(button, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_pad_top(button, 4, 0);
        lv_label_set_long_mode(button, LV_LABEL_LONG_CLIP);
    }
    lv_obj_set_pos(g_mediaDeleteOk, 6, 39);
    lv_obj_set_pos(g_mediaDeleteCancel, 58, 39);
    lv_label_set_text(g_mediaDeleteOk, "OK");
    lv_label_set_text(g_mediaDeleteCancel, "CANCEL");
}

void styleMediaDeleteChoice(lv_obj_t *label, bool selected)
{
    if (label == nullptr) {
        return;
    }
    lv_obj_set_style_bg_color(label, selected ? lv_color_hex(0xFFFFFF) : lv_color_hex(0x1C2A34), 0);
    lv_obj_set_style_text_color(label, selected ? lv_color_hex(0x05080C) : lv_color_hex(0xD8F2FF), 0);
    lv_obj_set_style_border_width(label, selected ? 0 : 1, 0);
    lv_obj_set_style_border_color(label, lv_color_hex(0x345A66), 0);
    lv_obj_set_style_border_opa(label, LV_OPA_COVER, 0);
}

void renderMediaDeleteModal()
{
    ensureMediaDeleteModal();
    if (g_mediaDeleteModal == nullptr) {
        return;
    }
    if (g_mediaDeleteTarget == MediaDeleteTarget::None) {
        setObjHiddenIfChanged(g_mediaDeleteModal, true);
        return;
    }
    const char *name = (g_mediaDeleteTarget == MediaDeleteTarget::Gif) ? "DELETE GIF" : "DELETE BMP";
    lv_label_set_text(g_mediaDeleteTitle, name);
    styleMediaDeleteChoice(g_mediaDeleteOk, g_mediaDeleteConfirmOk);
    styleMediaDeleteChoice(g_mediaDeleteCancel, !g_mediaDeleteConfirmOk);
    setObjHiddenIfChanged(g_mediaDeleteModal, false);
    lv_obj_move_foreground(g_mediaDeleteModal);
}

bool mediaFileIsWsa(const char *name)
{
    if (name == nullptr) {
        return false;
    }
    const char *ext = std::strrchr(name, '.');
    if (ext == nullptr) {
        return false;
    }
    return (std::tolower(static_cast<unsigned char>(ext[1])) == 'w') &&
           (std::tolower(static_cast<unsigned char>(ext[2])) == 's') &&
           (std::tolower(static_cast<unsigned char>(ext[3])) == 'a') &&
           (ext[4] == '\0');
}

std::uint16_t readLe16(const std::uint8_t *data)
{
    return static_cast<std::uint16_t>(data[0]) | (static_cast<std::uint16_t>(data[1]) << 8);
}

std::uint32_t readLe32(const std::uint8_t *data)
{
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) | (static_cast<std::uint32_t>(data[3]) << 24);
}

void closeWsaAnimation()
{
    if (g_wsaFile != nullptr) {
        std::fclose(g_wsaFile);
        g_wsaFile = nullptr;
    }
    if (g_wsaFrameBuffer != nullptr) {
        heap_caps_free(g_wsaFrameBuffer);
        g_wsaFrameBuffer = nullptr;
    }
    g_wsaLoadedName[0] = '\0';
    g_wsaFrameCount = 0U;
    g_wsaFrameDelayMs = 100U;
    g_wsaImageDsc.data = nullptr;
}

void configureWsaImageDsc(const std::uint8_t *frame)
{
    std::memset(&g_wsaImageDsc, 0, sizeof(g_wsaImageDsc));
    g_wsaImageDsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    g_wsaImageDsc.header.cf = LV_COLOR_FORMAT_RGB565;
    g_wsaImageDsc.header.w = kWsaWidth;
    g_wsaImageDsc.header.h = kWsaHeight;
    g_wsaImageDsc.header.stride = kWsaWidth * 2U;
    g_wsaImageDsc.data_size = kWsaFrameBytes;
    g_wsaImageDsc.data = frame;
}

bool loadWsaFrame(std::uint32_t index)
{
    if (g_wsaFrameBuffer == nullptr || g_wsaFrameCount == 0U) {
        return false;
    }
    index %= g_wsaFrameCount;
    configureWsaImageDsc(g_wsaFrameBuffer + (index * kWsaFrameBytes));
    g_mediaFrameIndex = index;
    g_mediaFrameLastUs = esp_timer_get_time();
    if (g_mediaImage != nullptr) {
        lv_image_set_src(g_mediaImage, &g_wsaImageDsc);
        lv_obj_invalidate(g_mediaImage);
    }
    return true;
}

bool loadWsaAnimation(const char *name)
{
    if (name == nullptr || name[0] == '\0' || !mediaFileIsWsa(name)) {
        return false;
    }
    if (g_wsaFrameBuffer != nullptr && std::strcmp(g_wsaLoadedName, name) == 0) {
        return true;
    }
    closeWsaAnimation();
    char path[160]{};
    if (!mediaFilePath(name, path, sizeof(path))) {
        return false;
    }
    FILE *fp = std::fopen(path, "rb");
    if (fp == nullptr) {
        ESP_LOGE(kTag, "WSA open failed path=%s", path);
        return false;
    }
    std::uint8_t header[kWsaHeaderBytes]{};
    if (std::fread(header, 1U, sizeof(header), fp) != sizeof(header)) {
        std::fclose(fp);
        return false;
    }
    const std::uint32_t magic = readLe32(header);
    const std::uint16_t width = readLe16(header + 4);
    const std::uint16_t height = readLe16(header + 6);
    const std::uint16_t frameCount = readLe16(header + 8);
    const std::uint16_t delayMs = readLe16(header + 10);
    const std::uint32_t frameBytes = readLe32(header + 12);
    if (magic != kWsaMagic || width != kWsaWidth || height != kWsaHeight || frameCount == 0U ||
        frameCount > 240U || frameBytes != kWsaFrameBytes) {
        std::fclose(fp);
        ESP_LOGE(kTag,
                 "WSA header invalid magic=%08lx %ux%u frames=%u delay=%u frameBytes=%lu",
                 static_cast<unsigned long>(magic),
                 width,
                 height,
                 frameCount,
                 delayMs,
                 static_cast<unsigned long>(frameBytes));
        return false;
    }
    const std::size_t totalBytes = static_cast<std::size_t>(frameCount) * kWsaFrameBytes;
    auto *frames = static_cast<std::uint8_t *>(heap_caps_malloc(totalBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (frames == nullptr) {
        std::fclose(fp);
        ESP_LOGE(kTag, "WSA cache alloc failed frames=%u bytes=%lu", frameCount, static_cast<unsigned long>(totalBytes));
        return false;
    }
    const std::size_t read = std::fread(frames, 1U, totalBytes, fp);
    std::fclose(fp);
    if (read != totalBytes) {
        heap_caps_free(frames);
        ESP_LOGE(kTag, "WSA cache read failed name=%s read=%lu expected=%lu",
                 name,
                 static_cast<unsigned long>(read),
                 static_cast<unsigned long>(totalBytes));
        return false;
    }
    g_wsaFrameBuffer = frames;
    g_wsaFrameCount = frameCount;
    g_wsaFrameDelayMs = std::max<std::uint16_t>(20U, delayMs);
    std::snprintf(g_wsaLoadedName, sizeof(g_wsaLoadedName), "%s", name);
    if (!loadWsaFrame(0U)) {
        closeWsaAnimation();
        return false;
    }
    ESP_LOGI(kTag,
             "media WSA cached name=%s frames=%u delay=%ums bytes=%lu",
             name,
             frameCount,
             g_wsaFrameDelayMs,
             static_cast<unsigned long>(totalBytes));
    return true;
}

void ensureMediaObjects()
{
    if (g_mediaFrame != nullptr) {
        return;
    }
    g_mediaFrame = lv_obj_create(g_screen);
    lv_obj_remove_style_all(g_mediaFrame);
    lv_obj_clear_flag(g_mediaFrame, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_mediaFrame, 0, 0);
    lv_obj_set_size(g_mediaFrame, kPanelW, kPanelH);
    lv_obj_set_style_bg_color(g_mediaFrame, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(g_mediaFrame, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_mediaFrame, 0, 0);
    lv_obj_set_style_pad_all(g_mediaFrame, 0, 0);

    g_mediaImage = lv_image_create(g_mediaFrame);
    lv_obj_set_pos(g_mediaImage, 0, 0);
    lv_obj_set_size(g_mediaImage, kPanelW, kPanelH);
    lv_image_set_inner_align(g_mediaImage, LV_IMAGE_ALIGN_CENTER);

#if LV_USE_GIF
    g_mediaGif = lv_gif_create(g_mediaFrame);
    lv_obj_set_pos(g_mediaGif, 0, 0);
    lv_obj_set_size(g_mediaGif, kPanelW, kPanelH);
    lv_gif_set_auto_pause_invisible(g_mediaGif, true);
#endif

    g_mediaText = lv_label_create(g_mediaFrame);
    lv_obj_remove_style_all(g_mediaText);
    lv_obj_set_pos(g_mediaText, 0, 58);
    lv_obj_set_size(g_mediaText, kPanelW, 16);
    lv_obj_set_style_text_font(g_mediaText, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(g_mediaText, lv_color_hex(0x9FB5C8), 0);
    lv_obj_set_style_text_align(g_mediaText, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_mediaText, LV_LABEL_LONG_CLIP);
}

void hideMediaObjects()
{
    closeWsaAnimation();
    if (g_mediaImage != nullptr) {
        lv_image_set_src(g_mediaImage, nullptr);
    }
#if LV_USE_GIF
    if (g_mediaGif != nullptr) {
        lv_gif_pause(g_mediaGif);
        setObjHiddenIfChanged(g_mediaGif, true);
    }
#endif
    setObjHiddenIfChanged(g_mediaFrame, true);
    g_mediaLoadedPreview = MediaPreviewSource::Auto;
}

void showMediaPreview()
{
    ensureMediaObjects();
    setObjHiddenIfChanged(g_mediaFrame, false);
    setObjHiddenIfChanged(g_mediaImage, true);
#if LV_USE_GIF
    if (g_mediaGif != nullptr) {
        setObjHiddenIfChanged(g_mediaGif, true);
    }
#endif
    lv_image_set_src(g_mediaImage, nullptr);
    setObjHiddenIfChanged(g_mediaText, false);

    if (g_mediaPreview == MediaPreviewSource::Auto) {
        g_mediaPreview = mediaSourceFromSetting(copyAppState().settings.mediaSource);
    }
    g_mediaPreview = resolveAvailableMediaSource(g_mediaPreview);

#if LV_USE_GIF
    if (g_mediaGif != nullptr) {
        setObjHiddenIfChanged(g_mediaGif, true);
    }
#endif

    if (!assetStorageReady() || !registerLvglStorageFs()) {
        setObjHiddenIfChanged(g_mediaText, true);
        return;
    }

    const AppState state = copyAppState();
    const char *activeGifFile = mediaGifFileForPreview(state);
    const char *activeBmpFile = mediaBmpFileForPreview(state);
    const bool gif = mediaFileExists(activeGifFile);
    const bool bmp = mediaFileExists(activeBmpFile);
    char gifPath[64]{};
    char bmpPath[64]{};
    mediaLvglPath(activeGifFile, gifPath, sizeof(gifPath));
    mediaLvglPath(activeBmpFile, bmpPath, sizeof(bmpPath));

    if ((g_mediaPreview == MediaPreviewSource::UploadedGif) && gif && mediaFileIsWsa(activeGifFile)) {
        setObjHiddenIfChanged(g_mediaText, true);
        setObjHiddenIfChanged(g_mediaImage, false);
        lv_obj_center(g_mediaImage);
#if LV_USE_GIF
        if (g_mediaGif != nullptr) {
            lv_gif_pause(g_mediaGif);
            setObjHiddenIfChanged(g_mediaGif, true);
        }
#endif
        if ((g_mediaLoadedPreview != g_mediaPreview) || (std::strcmp(g_wsaLoadedName, activeGifFile) != 0)) {
            if (!loadWsaAnimation(activeGifFile)) {
                setObjHiddenIfChanged(g_mediaText, false);
                lv_label_set_text(g_mediaText, "WSA ERR");
                return;
            }
            g_mediaLoadedPreview = g_mediaPreview;
        }
        return;
    }

#if LV_USE_GIF
    if ((g_mediaPreview == MediaPreviewSource::UploadedGif) && gif && gifPath[0] != '\0' && g_mediaGif != nullptr) {
        closeWsaAnimation();
        setObjHiddenIfChanged(g_mediaText, true);
        setObjHiddenIfChanged(g_mediaGif, false);
        lv_obj_center(g_mediaGif);
        if (g_mediaLoadedPreview != g_mediaPreview) {
            lv_gif_set_src(g_mediaGif, gifPath);
            lv_gif_restart(g_mediaGif);
            ESP_LOGI(kTag, "media uploaded gif load=%d path=%s", lv_gif_is_loaded(g_mediaGif) ? 1 : 0, gifPath);
            g_mediaLoadedPreview = g_mediaPreview;
        }
        return;
    }
#endif

    if ((g_mediaPreview == MediaPreviewSource::UploadedBmp) && bmp && bmpPath[0] != '\0') {
        setObjHiddenIfChanged(g_mediaText, true);
        setObjHiddenIfChanged(g_mediaImage, false);
        lv_obj_center(g_mediaImage);
        lv_image_set_src(g_mediaImage, bmpPath);
        g_mediaLoadedPreview = g_mediaPreview;
        return;
    }

    setObjHiddenIfChanged(g_mediaText, true);
}

void updateBuiltinMediaAnimation()
{
    if ((g_mediaPreview == MediaPreviewSource::UploadedGif) && (g_mediaLoadedPreview == MediaPreviewSource::UploadedGif) &&
        (g_wsaFrameBuffer != nullptr) && (g_mediaImage != nullptr) && (g_mediaFrame != nullptr) &&
        !lv_obj_has_flag(g_mediaFrame, LV_OBJ_FLAG_HIDDEN)) {
        const std::int64_t nowUs = esp_timer_get_time();
        if ((nowUs - g_mediaFrameLastUs) < static_cast<std::int64_t>(g_wsaFrameDelayMs * 1000U)) {
            return;
        }
        if (!loadWsaFrame((g_mediaFrameIndex + 1U) % std::max<std::uint16_t>(1U, g_wsaFrameCount))) {
            closeWsaAnimation();
        }
        return;
    }

    return;
}

std::uint32_t measureLvglElapsedMs(std::int64_t &lastTickUs, bool &clamped)
{
    const int64_t nowUs = esp_timer_get_time();
    std::uint32_t elapsedMs = static_cast<std::uint32_t>(std::max<int64_t>(1, (nowUs - lastTickUs) / 1000));
    clamped = elapsedMs > kMaxLvglTickStepMs;
    elapsedMs = std::min<std::uint32_t>(elapsedMs, kMaxLvglTickStepMs);
    lastTickUs = clamped ? nowUs : lastTickUs + elapsedMs * 1000LL;
    return elapsedMs;
}

void tickLvglElapsed(std::int64_t &lastTickUs)
{
    bool clamped = false;
    g_lvglPort.tick(measureLvglElapsedMs(lastTickUs, clamped));
}

void showRow(int index, const char *text, bool selected, bool accent = false, int logicalIndex = -1)
{
    if ((index < 0) || (index >= kVisibleRows) || (g_rows[index].box == nullptr) ||
        (g_rows[index].title == nullptr) || (g_rows[index].value == nullptr)) {
        return;
    }
    const AppState state = copyAppState();
    const bool homeRow = state.page == ScreenPage::Status;
    setObjPosIfChanged(g_rows[index].box, g_rows[index].baseX, g_rows[index].baseY);
    applyRowChrome(g_rows[index], selected, homeRow);
    setObjHiddenIfChanged(g_rows[index].box, false);
    moveRowForegroundOnNewSelection(g_rows[index], selected);
    if (selected && g_forceSelectionBounce) {
        bounceSelectionObj(g_rows[index].box, g_rows[index].baseY);
        g_rows[index].selected = selected;
    } else {
        animateRowSelect(g_rows[index], selected);
    }

    char title[24]{};
    char value[40]{};
    const char *sep = std::strchr(text, '|');
    if (sep != nullptr) {
        const std::size_t first = std::min<std::size_t>(static_cast<std::size_t>(sep - text), 22U);
        std::memcpy(title, text, first);
        title[first] = '\0';
        std::snprintf(value, sizeof(value), "%s", sep + 1);
    } else {
        std::snprintf(title, sizeof(title), "%s", text);
        value[0] = '\0';
    }
    const std::uint8_t itemIndex = static_cast<std::uint8_t>((logicalIndex >= 0) ? logicalIndex : index);
    const char *suffix = rowSuffix(state.page, itemIndex, g_editMode);
    const char *icon = rowIcon(state.page, itemIndex);
    const bool hasSuffix = suffix[0] != '\0';
    const bool ipListRow = (state.page == ScreenPage::Ip) && (g_editMode == EditMode::None) && (itemIndex < 2U);
    if ((icon[0] != '\0') && (g_rows[index].iconGlyph != nullptr)) {
        const int textY = std::max(1, (g_rows[index].height - 12) / 2);
        setRowLabelText(g_rows[index].iconGlyph, g_rows[index].iconText, icon);
        setObjPosIfChanged(g_rows[index].iconGlyph, 3, textY);
        setObjSizeIfChanged(g_rows[index].iconGlyph, 20, 13);
        setLabelFontIfChanged(g_rows[index].iconGlyph, g_rows[index].iconFont, &lv_font_montserrat_12);
        lv_obj_set_style_text_align(g_rows[index].iconGlyph, LV_TEXT_ALIGN_CENTER, 0);
        setObjPosIfChanged(g_rows[index].title, 25, textY);
        setObjSizeIfChanged(g_rows[index].title, 31, 12);
        setLabelFontIfChanged(g_rows[index].title, g_rows[index].titleFont, &lv_font_montserrat_12);
        lv_obj_set_style_text_align(g_rows[index].title, LV_TEXT_ALIGN_LEFT, 0);
        const int valueX = 57;
        setObjPosIfChanged(g_rows[index].value, valueX, textY);
        setObjSizeIfChanged(g_rows[index].value, g_rows[index].width - valueX - 6, 12);
        setLabelFontIfChanged(g_rows[index].value, g_rows[index].valueFont, &lv_font_montserrat_12);
        lv_obj_set_style_text_align(g_rows[index].value, LV_TEXT_ALIGN_RIGHT, 0);
    } else {
        if (g_rows[index].iconGlyph != nullptr) {
            setRowLabelText(g_rows[index].iconGlyph, g_rows[index].iconText, "");
        }
        const int textY = std::max(1, (g_rows[index].height - 14) / 2);
        setObjPosIfChanged(g_rows[index].title, 6, textY);
        const bool uartLiveRow = (state.page == ScreenPage::Uart) &&
                                 ((itemIndex == 0U) || (itemIndex == 3U) || (itemIndex == 4U));
        const int suffixSpace = hasSuffix ? 16 : 6;
        const int titleW = ipListRow ? 30 : 42;
        const int valueX = ipListRow ? 34 : 46;
        setObjSizeIfChanged(g_rows[index].title, titleW, 14);
        setLabelFontIfChanged(g_rows[index].title, g_rows[index].titleFont, &lv_font_montserrat_12);
        setObjPosIfChanged(g_rows[index].value, valueX, textY);
        setObjSizeIfChanged(g_rows[index].value,
                            g_rows[index].width - valueX - suffixSpace,
                            14);
        setLabelFontIfChanged(g_rows[index].value,
                              g_rows[index].valueFont,
                              &lv_font_montserrat_12);
        lv_label_set_long_mode(g_rows[index].value, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(g_rows[index].value,
                                    uartLiveRow ? LV_TEXT_ALIGN_LEFT : LV_TEXT_ALIGN_RIGHT,
                                    0);
        if (g_rows[index].suffix != nullptr) {
            setObjHiddenIfChanged(g_rows[index].suffix, false);
            setObjPosIfChanged(g_rows[index].suffix, g_rows[index].width - 17, textY);
            setObjSizeIfChanged(g_rows[index].suffix, 13, 14);
            setLabelFontIfChanged(g_rows[index].suffix, g_rows[index].suffixFont, &lv_font_montserrat_12);
        }
    }
    const char *valueText = value;
    const char *suffixText = suffix;
    if ((suffix[0] != '\0') && textIsBackRow(title)) {
        valueText = "";
    }
    if (g_rows[index].suffix != nullptr) {
        setRowLabelText(g_rows[index].suffix, g_rows[index].suffixText, suffixText);
    }
    setRowLabelText(g_rows[index].title, g_rows[index].titleText, title);
    setRowLabelText(g_rows[index].value, g_rows[index].valueText, valueText);
    const bool accentWasVisible =
        (g_rows[index].accentLine != nullptr) && !lv_obj_has_flag(g_rows[index].accentLine, LV_OBJ_FLAG_HIDDEN);
    setObjHiddenIfChanged(g_rows[index].accentLine, true);
    if (accentWasVisible) {
        invalidateRowStyle(g_rows[index]);
    }
    applyRowChrome(g_rows[index], selected, homeRow);
    g_rows[index].selected = selected;
    g_rows[index].accent = accent;
}

void moveSelection(int direction)
{
    const AppState state = copyAppState();
    if (g_editMode != EditMode::None) {
        return;
    }
    if (state.page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None) {
        g_mediaDeleteTarget = MediaDeleteTarget::None;
        markUiDirty();
        return;
    }
    const std::uint8_t count = rowCount(state.page);
    if (count == 0U) {
        return;
    }
    const std::uint8_t oldIndex = g_menuIndex;
    const std::uint8_t oldStart = windowStartIndex(state.page);
    g_selectionBounceFromY = selectionYForPage(state.page, oldIndex, oldStart);
    g_selectionBounceFromValid = true;
    for (std::uint8_t attempts = 0U; attempts < count; ++attempts) {
        if (direction >= 0) {
            g_menuIndex = static_cast<std::uint8_t>((g_menuIndex + 1U) % count);
        } else {
            g_menuIndex = (g_menuIndex == 0U) ? static_cast<std::uint8_t>(count - 1U) : static_cast<std::uint8_t>(g_menuIndex - 1U);
        }
        if (selectableRow(state.page, g_menuIndex)) {
            break;
        }
    }
    if (state.page == ScreenPage::Status) {
        g_statusMenuIndex = g_menuIndex;
    }
    g_lastMoveDirection = (direction >= 0) ? 1 : -1;
    g_forceSelectionBounce = true;
    const std::uint8_t newStart = windowStartIndex(state.page);
    const bool visibleWindowChanged = oldStart != newStart || oldIndex == g_menuIndex;
    if (state.page == ScreenPage::Status) {
        g_listMotion = false;
        return;
    }
    if (state.page == ScreenPage::MainMenu) {
        g_listMotion = false;
        g_statusMenuIndex = g_menuIndex;
        g_wheelPosTarget += ((direction >= 0) ? 1000 : -1000);
        g_wheelAnimPending = true;
        markSelectionDirty();
        return;
    } else if (visibleWindowChanged) {
        g_listMotion = true;
        markUiDirty();
    } else {
        markSelectionDirty();
    }
}

std::uint8_t rowCount(ScreenPage page)
{
    switch (page) {
    case ScreenPage::Status:
        return 0U;
    case ScreenPage::MainMenu:
        return 4U;
    case ScreenPage::CommHub:
        return 5U;
    case ScreenPage::ToolHub:
        return 3U;
    case ScreenPage::Wifi:
        return 4U;
    case ScreenPage::Uart:
        return 6U;
    case ScreenPage::Data:
        return 2U;
    case ScreenPage::Ip:
        return 5U;
    case ScreenPage::Can:
        return 7U;
    case ScreenPage::Pinout:
        return 1U;
    case ScreenPage::InfoOta:
        return 4U;
    case ScreenPage::Ota:
        return 5U;
    case ScreenPage::Media:
        return 6U;
    case ScreenPage::AboutInfo:
        return 5U;
    case ScreenPage::Style:
        return 5U;
    case ScreenPage::MediaPreview:
        return 1U;
    default:
        return 1U;
    }
}

bool selectableRow(ScreenPage page, std::uint8_t index)
{
    return !(page == ScreenPage::Uart && index == 0U);
}

std::size_t pageIndex(ScreenPage page)
{
    return static_cast<std::size_t>(page);
}

void saveCurrentPageIndex(ScreenPage page)
{
    const std::size_t index = pageIndex(page);
    if (index < g_pageMenuIndex.size()) {
        g_pageMenuIndex[index] = g_menuIndex;
    }
}

std::uint8_t restoredPageIndex(ScreenPage page)
{
    const std::size_t index = pageIndex(page);
    if (index >= g_pageMenuIndex.size()) {
        return 0U;
    }
    const std::uint8_t count = rowCount(page);
    return (g_pageMenuIndex[index] < count) ? g_pageMenuIndex[index] : 0U;
}

void setPage(ScreenPage page)
{
    const ScreenPage current = copyAppState().page;
    if (page == ScreenPage::Media && (current == ScreenPage::InfoOta || current == ScreenPage::Style)) {
        g_mediaParent = current;
    }
    if (page == ScreenPage::Pinout && current != ScreenPage::Pinout) {
        g_pinoutParent = current;
    }
    if (current == ScreenPage::Media && page != ScreenPage::Media) {
        g_mediaDeleteTarget = MediaDeleteTarget::None;
    }
    saveCurrentPageIndex(current);
    if (current == ScreenPage::MainMenu && page != ScreenPage::MainMenu) {
        g_statusMenuIndex = g_menuIndex;
    }
    withAppState([&](AppState &state) {
        state.page = page;
        state.settings.page = page;
    });
    if (page == ScreenPage::MainMenu) {
        g_menuIndex = g_statusMenuIndex & 3U;
    } else if (page == ScreenPage::Status) {
        g_menuIndex = 0U;
    } else if (page == ScreenPage::Media) {
        g_menuIndex = 0U;
    } else {
        g_menuIndex = restoredPageIndex(page);
    }
    if (!selectableRow(page, g_menuIndex)) {
        const std::uint8_t count = rowCount(page);
        for (std::uint8_t index = 0U; index < count; ++index) {
            if (selectableRow(page, index)) {
                g_menuIndex = index;
                break;
            }
        }
    }
    g_pageTransition = false;
    g_listMotion = false;
    markUiDirty();
}

void hideDigitEditor()
{
    for (auto *b : g_digitBoxes) {
        if (b != nullptr) setObjHiddenIfChanged(b, true);
    }
    if (g_digitUpArrow != nullptr) setObjHiddenIfChanged(g_digitUpArrow, true);
    if (g_digitDownArrow != nullptr) setObjHiddenIfChanged(g_digitDownArrow, true);
    if (g_digitUnitLabel != nullptr) setObjHiddenIfChanged(g_digitUnitLabel, true);
    if (g_digitHintBar != nullptr) setObjHiddenIfChanged(g_digitHintBar, true);
}

void hideThemePreview()
{
    if (g_themePreviewCard != nullptr) setObjHiddenIfChanged(g_themePreviewCard, true);
}

void hideBrightBar()
{
    if (g_brightBarTrack != nullptr) setObjHiddenIfChanged(g_brightBarTrack, true);
}

void hideWheelObjects()
{
    lv_anim_delete(&g_wheelAnimTag, wheelArcAnimExec);
    g_wheelAnimPending = false;
    if (g_wheelOrbitRing) setObjHiddenIfChanged(g_wheelOrbitRing, true);
    for (auto *node : g_wheelNodes) {
        if (node) setObjHiddenIfChanged(node, true);
    }
    if (g_wheelTitle) setObjHiddenIfChanged(g_wheelTitle, true);
    if (g_wheelSubtitle) setObjHiddenIfChanged(g_wheelSubtitle, true);
    lv_anim_delete(&g_wheelAnimTag, wheelArcAnimExec);
    g_wheelAnimPending = false;
    if (g_wheelOrbitRing) setObjHiddenIfChanged(g_wheelOrbitRing, true);
    for (auto *node : g_wheelNodes) {
        if (node) setObjHiddenIfChanged(node, true);
    }
    if (g_wheelTitle) setObjHiddenIfChanged(g_wheelTitle, true);
    if (g_wheelSubtitle) setObjHiddenIfChanged(g_wheelSubtitle, true);
    if (g_wheelCenterCard) setObjHiddenIfChanged(g_wheelCenterCard, true);
    if (g_wheelLeftPeek) setObjHiddenIfChanged(g_wheelLeftPeek, true);
    if (g_wheelRightPeek) setObjHiddenIfChanged(g_wheelRightPeek, true);
    for (auto *dot : g_wheelDots) {
        if (dot) setObjHiddenIfChanged(dot, true);
    }
    if (g_dashWifiIcon) setObjHiddenIfChanged(g_dashWifiIcon, true);
    if (g_dashNetMode) setObjHiddenIfChanged(g_dashNetMode, true);
    if (g_dashNetBand) setObjHiddenIfChanged(g_dashNetBand, true);
    if (g_dashIpLabel) setObjHiddenIfChanged(g_dashIpLabel, true);
    for (std::size_t i = 0; i < g_dashRowIcons.size(); ++i) {
        if (g_dashRowIcons[i]) setObjHiddenIfChanged(g_dashRowIcons[i], true);
        if (g_dashRowTitles[i]) setObjHiddenIfChanged(g_dashRowTitles[i], true);
        if (g_dashRowValues[i]) setObjHiddenIfChanged(g_dashRowValues[i], true);
    }
    if (g_dashNavPill) setObjHiddenIfChanged(g_dashNavPill, true);
}

const char *wheelIcon(std::uint8_t idx)
{
    switch (idx & 3U) {
    case 0U: return LV_SYMBOL_WIFI;
    case 1U: return LV_SYMBOL_SHUFFLE;
    case 2U: return LV_SYMBOL_IMAGE;
    default: return LV_SYMBOL_SETTINGS;
    }
}

std::uint32_t wheelAccent(std::uint8_t, bool light)
{
    return light ? 0x111111U : 0xFAFAFAU;
}

std::uint32_t wheelCardBg(std::uint8_t, bool light)
{
    return light ? 0xFFFFFFU : 0x18181BU;
}

void renderStatusPage(const AppState &state)
{
    hideHomeRows();
    if (g_apIndicator) setObjHiddenIfChanged(g_apIndicator, true);
    if (g_staIndicator) setObjHiddenIfChanged(g_staIndicator, true);
    for (int i = 0; i < kVisibleRows; ++i) {
        hideRow(i);
    }
    lv_anim_delete(&g_wheelAnimTag, wheelArcAnimExec);
    g_wheelAnimPending = false;
    if (g_wheelOrbitRing) setObjHiddenIfChanged(g_wheelOrbitRing, true);
    for (auto *node : g_wheelNodes) {
        if (node) setObjHiddenIfChanged(node, true);
    }
    if (g_wheelTitle) setObjHiddenIfChanged(g_wheelTitle, true);
    if (g_wheelSubtitle) setObjHiddenIfChanged(g_wheelSubtitle, true);
    if (g_wheelCenterCard) setObjHiddenIfChanged(g_wheelCenterCard, true);
    if (g_wheelLeftPeek) setObjHiddenIfChanged(g_wheelLeftPeek, true);
    if (g_wheelRightPeek) setObjHiddenIfChanged(g_wheelRightPeek, true);
    for (auto *dot : g_wheelDots) {
        if (dot) setObjHiddenIfChanged(dot, true);
    }
    if (g_dashWifiIcon == nullptr || g_dashIpLabel == nullptr) {
        return;
    }

    const auto pal = uiPalette(g_activeTheme);

    const char *netModeText = wifiModeName(state.settings.wifiMode);
    if (state.settings.wifiMode == WifiMode::ApSta) {
        netModeText = state.staConnected ? "AP+STA" : "AP";
    }
    const char *bandText = (state.settings.wifiBand == WifiBand::Ghz5) ? "5 GHz" : "2.4G";
    const bool netOnline = state.staConnected || state.apStarted;

    char ipText[24]{};
    if (state.staConnected && std::strcmp(state.ip, "0.0.0.0") != 0) {
        std::snprintf(ipText, sizeof(ipText), "%s", state.ip);
    } else if (state.apStarted) {
        formatIp(state.settings.apIp, ipText, sizeof(ipText));
    } else if (state.settings.wifiMode == WifiMode::Off) {
        std::snprintf(ipText, sizeof(ipText), "Offline");
    } else {
        std::snprintf(ipText, sizeof(ipText), "Connecting");
    }

    char uartLabel[12]{};
    if (state.settings.uartChannel == UartBridgeChannel::Uart1) {
        std::snprintf(uartLabel, sizeof(uartLabel), "UART1");
    } else if (state.settings.uartChannel == UartBridgeChannel::Uart0) {
        std::snprintf(uartLabel, sizeof(uartLabel), "UART0");
    } else {
        std::snprintf(uartLabel, sizeof(uartLabel), "UART");
    }
    char uartVal[16]{};
    std::snprintf(uartVal, sizeof(uartVal), "%lu", static_cast<unsigned long>(state.settings.uartBaud));

    char canVal[16]{};
    formatShortRate(canVal, sizeof(canVal), state.settings.canNominalBitrate);

    char udpVal[16]{};
    std::snprintf(udpVal, sizeof(udpVal), "%u", static_cast<unsigned>(state.settings.udpLocalPort));

    setObjHiddenIfChanged(g_dashWifiIcon, false);
    setObjHiddenIfChanged(g_dashNetMode, false);
    setObjHiddenIfChanged(g_dashNetBand, false);
    setObjHiddenIfChanged(g_dashIpLabel, false);
    if (g_dashNavPill) {
        setObjHiddenIfChanged(g_dashNavPill, true);
    }

    lv_obj_set_style_text_color(g_dashWifiIcon, lv_color_hex(netOnline ? pal.accentHex : pal.subFg), 0);
    lv_obj_set_style_text_color(g_dashNetMode, lv_color_hex(pal.titleFg), 0);
    lv_obj_set_style_text_color(g_dashNetBand, lv_color_hex(pal.titleFg), 0);
    lv_obj_set_style_text_color(g_dashIpLabel, lv_color_hex(pal.titleFg), 0);
    setLabelTextIfChanged(g_dashNetMode, netModeText);
    setLabelTextIfChanged(g_dashNetBand, bandText);
    setLabelTextIfChanged(g_dashIpLabel, ipText);

    const char *rowIcons[3] = {LV_SYMBOL_USB, LV_SYMBOL_SHUFFLE, LV_SYMBOL_WIFI};
    const char *rowTitles[3] = {uartLabel, "CAN", "UDP"};
    const char *rowVals[3] = {uartVal, canVal, udpVal};
    const std::uint32_t rowIconColors[3] = {pal.accentHex, pal.titleFg, pal.subFg};
    for (std::size_t i = 0; i < 3U; ++i) {
        if (g_dashRowIcons[i]) {
            setObjHiddenIfChanged(g_dashRowIcons[i], false);
            lv_obj_set_style_text_color(g_dashRowIcons[i], lv_color_hex(rowIconColors[i]), 0);
            setLabelTextIfChanged(g_dashRowIcons[i], rowIcons[i]);
        }
        if (g_dashRowTitles[i]) {
            setObjHiddenIfChanged(g_dashRowTitles[i], false);
            lv_obj_set_style_text_color(g_dashRowTitles[i], lv_color_hex(pal.titleFg), 0);
            setLabelTextIfChanged(g_dashRowTitles[i], rowTitles[i]);
        }
        if (g_dashRowValues[i]) {
            setObjHiddenIfChanged(g_dashRowValues[i], false);
            lv_obj_set_style_text_color(g_dashRowValues[i], lv_color_hex(pal.titleFg), 0);
            setLabelTextIfChanged(g_dashRowValues[i], rowVals[i]);
        }
    }
}

void renderMainMenuPage(const AppState &state)
{
    hideHomeRows();
    if (g_apIndicator) setObjHiddenIfChanged(g_apIndicator, true);
    if (g_staIndicator) setObjHiddenIfChanged(g_staIndicator, true);
    for (int i = 0; i < kVisibleRows; ++i) {
        hideRow(i);
    }
    if (g_dashWifiIcon) setObjHiddenIfChanged(g_dashWifiIcon, true);
    if (g_dashNetMode) setObjHiddenIfChanged(g_dashNetMode, true);
    if (g_dashNetBand) setObjHiddenIfChanged(g_dashNetBand, true);
    if (g_dashIpLabel) setObjHiddenIfChanged(g_dashIpLabel, true);
    for (std::size_t i = 0; i < g_dashRowIcons.size(); ++i) {
        if (g_dashRowIcons[i]) setObjHiddenIfChanged(g_dashRowIcons[i], true);
        if (g_dashRowTitles[i]) setObjHiddenIfChanged(g_dashRowTitles[i], true);
        if (g_dashRowValues[i]) setObjHiddenIfChanged(g_dashRowValues[i], true);
    }
    if (g_dashNavPill) setObjHiddenIfChanged(g_dashNavPill, true);
    if (g_wheelOrbitRing == nullptr || g_wheelTitle == nullptr) {
        return;
    }

    const auto pal = uiPalette(g_activeTheme);
    const std::uint8_t cur = g_menuIndex & 3U;
    const char *titles[4] = {"Live", "Connect", "Tools", "System"};

    char subText[24]{};
    if (cur == 0U) {
        if (state.staConnected && std::strcmp(state.ip, "0.0.0.0") != 0) {
            std::snprintf(subText, sizeof(subText), "%s", state.ip);
        } else if (state.apStarted) {
            formatIp(state.settings.apIp, subText, sizeof(subText));
        } else {
            std::snprintf(subText, sizeof(subText), "Info / IP");
        }
    } else if (cur == 1U) {
        std::snprintf(subText, sizeof(subText), "%lu", static_cast<unsigned long>(state.settings.uartBaud));
    } else if (cur == 2U) {
        std::snprintf(subText, sizeof(subText), "Media / Pin");
    } else {
        std::snprintf(subText, sizeof(subText), "%s", themeName(state.settings.theme));
    }

    if (g_wheelCenterCard) setObjHiddenIfChanged(g_wheelCenterCard, true);
    if (g_wheelLeftPeek) setObjHiddenIfChanged(g_wheelLeftPeek, true);
    if (g_wheelRightPeek) setObjHiddenIfChanged(g_wheelRightPeek, true);
    setObjHiddenIfChanged(g_wheelOrbitRing, true);

    for (std::uint8_t i = 0U; i < 4U; ++i) {
        lv_obj_t *node = g_wheelNodes[i];
        lv_obj_t *ico = g_wheelNodeIcons[i];
        if (node == nullptr) {
            continue;
        }
        const bool active = (i == cur);
        lv_obj_set_style_bg_color(node, lv_color_hex(active ? pal.selBgHex : pal.peekBg), 0);
        lv_obj_set_style_border_color(node, lv_color_hex(active ? pal.accentHex : pal.peekBorder), 0);
        lv_obj_set_style_border_width(node, active ? 2 : 1, 0);
        if (ico != nullptr) {
            lv_obj_set_style_text_color(ico, lv_color_hex(active ? pal.accentHex : pal.peekIcon), 0);
            lv_obj_set_style_text_font(ico, active ? &lv_font_montserrat_28 : &lv_font_montserrat_16, 0);
        }
        if (active) {
            lv_obj_move_foreground(node);
        }
    }

    setObjHiddenIfChanged(g_wheelTitle, false);
    setObjPosIfChanged(g_wheelTitle, 12, 74);
    setObjSizeIfChanged(g_wheelTitle, 104, 15);
    lv_obj_set_style_text_font(g_wheelTitle, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_wheelTitle, lv_color_hex(pal.titleFg), 0);
    setLabelTextIfChanged(g_wheelTitle, titles[cur]);
    if (g_wheelSubtitle) {
        setObjHiddenIfChanged(g_wheelSubtitle, false);
        setObjPosIfChanged(g_wheelSubtitle, 6, 92);
        setObjSizeIfChanged(g_wheelSubtitle, 116, 13);
        lv_obj_set_style_text_font(g_wheelSubtitle, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(g_wheelSubtitle, lv_color_hex(pal.subFg), 0);
        setLabelTextIfChanged(g_wheelSubtitle, subText);
    }

    int dotX = 47;
    for (std::uint8_t i = 0U; i < 4U; ++i) {
        lv_obj_t *dot = g_wheelDots[i];
        if (dot == nullptr) {
            continue;
        }
        const bool active = (i == cur);
        const int dw = active ? 14 : 5;
        setObjHiddenIfChanged(dot, false);
        setObjPosIfChanged(dot, dotX, 112);
        setObjSizeIfChanged(dot, dw, 4);
        lv_obj_set_style_bg_color(dot, lv_color_hex(active ? pal.accentHex : pal.dotOff), 0);
        dotX += dw + 5;
    }

    if (g_lastRenderedPage != ScreenPage::MainMenu) {
        g_wheelPosCur = static_cast<std::int32_t>(cur) * 1000;
        g_wheelPosTarget = g_wheelPosCur;
        g_wheelAnimPending = false;
        lv_anim_delete(&g_wheelAnimTag, wheelArcAnimExec);
        wheelArcAnimExec(nullptr, g_wheelPosTarget);
    } else if (g_wheelAnimPending) {
        g_wheelAnimPending = false;
        lv_anim_delete(&g_wheelAnimTag, wheelArcAnimExec);
        if (state.settings.animation == 0U) {
            g_wheelPosCur = g_wheelPosTarget;
            wheelArcAnimExec(nullptr, g_wheelPosTarget);
        } else {
            const std::uint32_t animDuration = std::max<std::uint32_t>(100U, (200U * state.settings.animation) / 100U);
            lv_anim_t a;
            lv_anim_init(&a);
            lv_anim_set_var(&a, &g_wheelAnimTag);
            lv_anim_set_exec_cb(&a, wheelArcAnimExec);
            lv_anim_set_values(&a, g_wheelPosCur, g_wheelPosTarget);
            lv_anim_set_duration(&a, animDuration);
            lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
            lv_anim_start(&a);
        }
    } else if (lv_anim_get(&g_wheelAnimTag, wheelArcAnimExec) == nullptr) {
        wheelArcAnimExec(nullptr, g_wheelPosTarget);
    }
}

void renderCommHubPage(const AppState &state)
{
    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensureFixedRows();
    char wifiVal[24]{};
    const char *wMode = (state.settings.wifiMode == WifiMode::ApSta) ? "DUAL" : wifiModeName(state.settings.wifiMode);
    std::snprintf(wifiVal, sizeof(wifiVal), "%s %s", wMode, bandShort(state.settings.wifiBand));
    char uartVal[24]{};
    std::snprintf(uartVal, sizeof(uartVal), "%lu", static_cast<unsigned long>(state.settings.uartBaud));
    char canVal[16]{};
    formatShortRate(canVal, sizeof(canVal), state.settings.canNominalBitrate);
    const char *titles[5] = {"Wi-Fi", "UART", "CAN", "Data", "Back"};
    const char *vals[5] = {wifiVal, uartVal, canVal,
                           dataModeName(state.settings.dataMode), ""};
    const char *sufs[5] = {navRight(), navRight(), navRight(), "", navLeft()};
    const std::uint8_t start = windowStartIndex(ScreenPage::CommHub);
    for (int slot = 0; slot < 4; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        setFixedRow(slot, titles[item], vals[item], g_menuIndex == item, sufs[item]);
    }
    if (g_fixedRows[4].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[4].box, true);
    }
}

void renderToolHubPage(const AppState &state)
{
    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensureFixedRows();
    setFixedRow(0, "Pinout", "GPIO", g_menuIndex == 0U, navRight());
    setFixedRow(1, "Media", "GIF/BMP", g_menuIndex == 1U, navRight());
    setFixedRow(2, "Back", "", g_menuIndex == 2U, navLeft());
    if (g_fixedRows[3].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[3].box, true);
    }
    if (g_fixedRows[4].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[4].box, true);
    }
}

void renderWifiPage(const AppState &state)
{
    char rows[4][48]{};
    std::snprintf(rows[0], sizeof(rows[0]), "MODE|%s", wifiModeName(state.settings.wifiMode));
    std::snprintf(rows[1], sizeof(rows[1]), "BAND|%s", bandShort(state.settings.wifiBand));
    std::snprintf(rows[2], sizeof(rows[2]), "SSID|%.12s", state.settings.wifiSsid);
    std::snprintf(rows[3], sizeof(rows[3]), "BACK|HOME");

    const std::uint8_t start = windowStartIndex(ScreenPage::Wifi);
    const std::uint8_t visible = visibleWindowRows(ScreenPage::Wifi);
    for (std::uint8_t slot = 0U; slot < visible; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        showRow(slot, rows[item], g_menuIndex == item, item != 2U, item);
    }
    for (std::uint8_t slot = visible; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
}

void renderDigitEditor(const char *unitText, std::uint32_t value, std::uint8_t activeDigit)
{
    if (g_digitBoxes[0] == nullptr || g_digitUpArrow == nullptr || g_digitDownArrow == nullptr || g_digitHintBar == nullptr) {
        return;
    }
    const auto pal = uiPalette(g_activeTheme);
    char digits[16]{};
    std::snprintf(digits, sizeof(digits), "%07lu", static_cast<unsigned long>(value));
    const std::size_t len = 7U;
    const int boxW = 16;
    const int totalW = static_cast<int>(len) * boxW;
    const int startX = (kPanelW - totalW) / 2;
    const std::uint8_t bitPower = (activeDigit < len) ? activeDigit : 0U;
    const std::size_t clampedActive = (len - 1U) - static_cast<std::size_t>(bitPower);

    for (std::size_t i = 0; i < g_digitBoxes.size(); ++i) {
        if (i >= len) {
            setObjHiddenIfChanged(g_digitBoxes[i], true);
            continue;
        }
        const bool isActive = (i == clampedActive);
        const int bx = startX + static_cast<int>(i) * boxW;
        setObjHiddenIfChanged(g_digitBoxes[i], false);
        setObjPosIfChanged(g_digitBoxes[i], bx, 46);
        setObjSizeIfChanged(g_digitBoxes[i], boxW, 24);
        lv_obj_set_style_bg_opa(g_digitBoxes[i], isActive ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_digitBoxes[i], lv_color_hex(pal.selBgHex), 0);
        lv_obj_set_style_radius(g_digitBoxes[i], 5, 0);
        if (g_digitLabels[i] != nullptr) {
            char ch[2] = {digits[i], '\0'};
            setObjSizeIfChanged(g_digitLabels[i], boxW, 22);
            lv_obj_set_style_text_color(g_digitLabels[i], lv_color_hex(pal.titleFg), 0);
            setLabelTextIfChanged(g_digitLabels[i], ch);
        }
    }
    const int activeCenterX = startX + static_cast<int>(clampedActive) * boxW + (boxW - 14) / 2;
    setObjHiddenIfChanged(g_digitUpArrow, false);
    setObjPosIfChanged(g_digitUpArrow, activeCenterX, 30);
    lv_obj_set_style_text_color(g_digitUpArrow, lv_color_hex(pal.accentHex), 0);

    setObjHiddenIfChanged(g_digitDownArrow, false);
    setObjPosIfChanged(g_digitDownArrow, activeCenterX, 72);
    lv_obj_set_style_text_color(g_digitDownArrow, lv_color_hex(pal.accentHex), 0);

    if (g_digitUnitLabel != nullptr) {
        setObjHiddenIfChanged(g_digitUnitLabel, false);
        lv_obj_set_style_text_color(g_digitUnitLabel, lv_color_hex(pal.subFg), 0);
        setLabelTextIfChanged(g_digitUnitLabel, unitText);
    }

    setObjHiddenIfChanged(g_digitHintBar, false);
    lv_obj_set_style_bg_color(g_digitHintBar, lv_color_hex(pal.selBgHex), 0);
    if (g_digitHintLeft != nullptr) {
        lv_obj_set_style_text_color(g_digitHintLeft, lv_color_hex(pal.titleFg), 0);
    }
    if (g_digitHintRight != nullptr) {
        lv_obj_set_style_text_color(g_digitHintRight, lv_color_hex(pal.accentHex), 0);
    }
}

void renderUartPage(const AppState &state)
{
    char row[48]{};
    const std::uint32_t baud = (g_editMode == EditMode::Baud) ? g_editBaud : state.settings.uartBaud;
    if (g_editMode == EditMode::Baud) {
        for (int i = 0; i < kVisibleRows; ++i) {
            hideRow(i);
        }
        hideUartEditRows();
        setLabelTextIfChanged(g_title, "Baud rate");
        renderDigitEditor("baud", baud, g_editDigit);
    } else {
        char uartRx[12]{};
        char uartTx[12]{};
        char hwFrame[10]{};
        char hwParity[10]{};
        char hwOverflow[10]{};
        char hwFull[10]{};
        const char *rows[6]{};
        char row0[48]{};
        char row1[48]{};
        char row2[48]{};
        char row3[48]{};
        char row4[48]{};
        char row5[48]{};
        formatCount(uartRx, sizeof(uartRx), state.uartRxBytes);
        formatCount(uartTx, sizeof(uartTx), state.uartTxBytes);
        formatCount(hwFrame, sizeof(hwFrame), state.uartHwFrameErrors);
        formatCount(hwParity, sizeof(hwParity), state.uartHwParityErrors);
        formatCount(hwOverflow, sizeof(hwOverflow), state.uartHwFifoOverflows);
        formatCount(hwFull, sizeof(hwFull), state.uartHwBufferFull);
        std::snprintf(row0, sizeof(row0), "DATA|%.18s", state.uartPreview);
        std::snprintf(row, sizeof(row), "BAUD|%lu", static_cast<unsigned long>(baud));
        std::snprintf(row1, sizeof(row1), "%s", row);
        std::snprintf(row2, sizeof(row2), "CH|%s", uartChannelName(state.settings.uartChannel));
        std::snprintf(row3, sizeof(row3), "RXTX|%s/%s", uartRx, uartTx);
        std::snprintf(row4, sizeof(row4), "H/W|F%sP%sO%sB%s", hwFrame, hwParity, hwOverflow, hwFull);
        std::snprintf(row5, sizeof(row5), "BACK|HOME");
        rows[0] = row0;
        rows[1] = row1;
        rows[2] = row2;
        rows[3] = row3;
        rows[4] = row4;
        rows[5] = row5;
        const std::uint8_t start = windowStartIndex(ScreenPage::Uart);
        const std::uint8_t visible = std::min<std::uint8_t>(visibleWindowRows(ScreenPage::Uart), rowCount(ScreenPage::Uart));
        for (std::uint8_t slot = 0U; slot < visible; ++slot) {
            const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
            showRow(slot, rows[item], g_menuIndex == item, item == 1U || item == 2U || item == 5U, item);
        }
        for (std::uint8_t slot = visible; slot < kVisibleRows; ++slot) {
            hideRow(slot);
        }
        return;
    }
    hideRow(3);
    hideRow(4);
    hideRow(5);
}

void renderIpPage(const AppState &state)
{
    char udpIp[32]{};
    char localPort[24]{};
    char remotePort[24]{};
    char apIp[32]{};

    const bool editing = (g_editMode == EditMode::UdpIp) || (g_editMode == EditMode::ApIp) ||
                         (g_editMode == EditMode::UdpLocalPort) || (g_editMode == EditMode::UdpRemotePort);
    if (g_editMode == EditMode::UdpIp) {
        formatIpEdit(g_editIp, g_editOctet, udpIp, sizeof(udpIp));
        formatIp(state.settings.apIp, apIp, sizeof(apIp));
    } else if (g_editMode == EditMode::ApIp) {
        formatIp(state.settings.udpRemoteIp, udpIp, sizeof(udpIp));
        formatIpEdit(g_editIp, g_editOctet, apIp, sizeof(apIp));
    } else {
        formatIp(state.settings.udpRemoteIp, udpIp, sizeof(udpIp));
        formatIp(state.settings.apIp, apIp, sizeof(apIp));
    }
    if (g_editMode == EditMode::UdpLocalPort) {
        formatBaudEdit(localPort, sizeof(localPort), g_editPort, g_editDigit);
    } else {
        std::snprintf(localPort, sizeof(localPort), "%u", static_cast<unsigned>(state.settings.udpLocalPort));
    }
    if (g_editMode == EditMode::UdpRemotePort) {
        formatBaudEdit(remotePort, sizeof(remotePort), g_editPort, g_editDigit);
    } else {
        std::snprintf(remotePort, sizeof(remotePort), "%u", static_cast<unsigned>(state.settings.udpRemotePort));
    }

    ensureIpRows();
    for (int i = 0; i < kVisibleRows; ++i) {
        hideRow(i);
    }
    const char *titles[5] = {"UDP", "LOCAL", "PC", "AP", "BACK"};
    const char *values[5] = {udpIp, localPort, remotePort, apIp, "HOME"};
    const std::uint8_t start = windowStartIndex(ScreenPage::Ip);
    const std::uint8_t visible = visibleWindowRows(ScreenPage::Ip);
    for (std::uint8_t slot = 0U; slot < visible; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        const bool selected = g_menuIndex == item;
        const bool itemEditing =
            selected && (((item == 0U) && (g_editMode == EditMode::UdpIp)) ||
                         ((item == 1U) && (g_editMode == EditMode::UdpLocalPort)) ||
                         ((item == 2U) && (g_editMode == EditMode::UdpRemotePort)) ||
                         ((item == 3U) && (g_editMode == EditMode::ApIp)));
        const bool showSuffix = (item != 4U) && !editing;
        setIpPanelRow(slot, titles[item], values[item], selected, itemEditing, showSuffix);
    }
    for (std::uint8_t slot = visible; slot < g_ipRows.size(); ++slot) {
        if (g_ipRows[slot].box != nullptr) {
            setObjHiddenIfChanged(g_ipRows[slot].box, true);
        }
    }
}

void renderDataPage(const AppState &state)
{
    char row[48]{};
    std::snprintf(row, sizeof(row), "MODE|%s", dataModeName(state.settings.dataMode));
    showRow(0, row, g_menuIndex == 0U);
    showRow(1, "BACK|HOME", g_menuIndex == 1U, true);
    hideRow(2);
    hideRow(3);
    hideRow(4);
    hideRow(5);
}

void renderCanPage(const AppState &state)
{
    char rows[7][48]{};
    char nom[12]{};
    char data[12]{};
    formatShortRate(nom, sizeof(nom), state.settings.canNominalBitrate);
    formatShortRate(data, sizeof(data), state.settings.canDataBitrate);

    if ((g_editMode == EditMode::CanNominal) || (g_editMode == EditMode::CanData)) {
        const bool editNominal = (g_editMode == EditMode::CanNominal);
        for (int i = 0; i < kVisibleRows; ++i) {
            hideRow(i);
        }
        hideUartEditRows();
        setLabelTextIfChanged(g_title, editNominal ? "CAN nom" : "CAN data");
        renderDigitEditor("bps", g_editCanRate, g_editDigit);
        return;
    }

    std::snprintf(rows[0], sizeof(rows[0]), "MODE|%s", state.settings.canFdEnabled ? "FD" : "CAN");
    std::snprintf(rows[1], sizeof(rows[1]), "BRS|%s", state.settings.canFdEnabled ? (state.settings.canBitrateSwitch ? "ON" : "OFF") : "N/A");
    std::snprintf(rows[2], sizeof(rows[2]), "NOM|%s", nom);
    std::snprintf(rows[3], sizeof(rows[3]), "DATA|%s", state.settings.canFdEnabled ? data : "N/A");
    std::snprintf(rows[4], sizeof(rows[4]), "USE|%s", state.settings.canListenOnly ? "LISTEN" : "ACTIVE");
    if (state.settings.canFilterEnabled) {
        std::snprintf(rows[5], sizeof(rows[5]), "FLT|%lX-%lX",
                      static_cast<unsigned long>(state.settings.canFilterStart),
                      static_cast<unsigned long>(state.settings.canFilterEnd));
    } else {
        std::snprintf(rows[5], sizeof(rows[5]), "FLT|ALL");
    }
    std::snprintf(rows[6], sizeof(rows[6]), "BACK|HOME");
    const std::uint8_t start = windowStartIndex(ScreenPage::Can);
    const std::uint8_t visible = std::min<std::uint8_t>(visibleWindowRows(ScreenPage::Can), rowCount(ScreenPage::Can));
    for (std::uint8_t slot = 0U; slot < visible; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        const bool accent = (item == 0U && state.settings.canFdEnabled) || (item == 1U && state.settings.canBitrateSwitch) ||
                            (item == 2U && g_editMode == EditMode::CanNominal) || (item == 3U && g_editMode == EditMode::CanData) ||
                            (item == 4U && state.settings.canListenOnly) || (item == 5U && state.settings.canFilterEnabled) || item == 6U;
        showRow(slot, rows[item], g_menuIndex == item, accent, item);
    }
    for (std::uint8_t slot = visible; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
}

void renderPinPage()
{
    for (std::uint8_t slot = 0U; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensurePinoutDiagram();
    setPinGroup(0, 3, 22, 58, 51, false);
    setPinGroup(1, 3, 75, 58, 51, false);
    setPinGroup(3, 65, 22, 60, 48, false);
    setPinGroup(2, 65, 75, 60, 51, true);
}

void renderOtaPage(const AppState &state)
{
    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensureFixedRows();
    setFixedRow(0, "Display", themeName(state.settings.theme), g_menuIndex == 0U, navRight());
    setFixedRow(1, "Device", "INFO", g_menuIndex == 1U, navRight());
    setFixedRow(2, "OTA", state.otaStarted ? "ON" : "WEB", g_menuIndex == 2U, navRight());
    setFixedRow(3, "Back", "", g_menuIndex == 3U, navLeft());
    if (g_fixedRows[4].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[4].box, true);
    }
}

void renderOtaStatusPage(const AppState &state)
{
    const OtaStatus ota = g_ota.status();
    char received[12]{};
    char total[12]{};
    formatCount(received, sizeof(received), ota.receivedBytes);
    formatCount(total, sizeof(total), ota.totalBytes);
    const std::uint32_t progress =
        (ota.totalBytes == 0U) ? 0U : static_cast<std::uint32_t>((static_cast<std::uint64_t>(ota.receivedBytes) * 100U) / ota.totalBytes);
    const char *stateText = !state.otaStarted ? "OFF" : (ota.failed ? "FAIL" : (ota.updateReady ? "READY" : (ota.running ? "RUN" : "ON")));

    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensureFixedRows();
    char progVal[16]{};
    std::snprintf(progVal, sizeof(progVal), "%lu%%", static_cast<unsigned long>(progress));
    char bytesVal[32]{};
    std::snprintf(bytesVal, sizeof(bytesVal), "%s/%s", received, total);
    char partVal[24]{};
    std::snprintf(partVal, sizeof(partVal), "%.6s %.6s", ota.runningPartition, ota.updatePartition);
    const char *titles[5] = {"STATE", "PROG", "BYTES", "PART", "BACK"};
    const char *vals[5] = {stateText, progVal, bytesVal, partVal, ""};
    const char *sufs[5] = {"", "", "", "", navLeft()};
    const std::uint8_t start = windowStartIndex(ScreenPage::Ota);
    for (int slot = 0; slot < 4; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        setFixedRow(slot, titles[item], vals[item], g_menuIndex == item, sufs[item]);
    }
    if (g_fixedRows[4].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[4].box, true);
    }
}

bool cachedMediaFileExists(const char *name)
{
    if (name == nullptr || name[0] == '\0') {
        return false;
    }
    struct Entry {
        char name[40]{};
        bool exists = false;
        int64_t checkedUs = 0;
    };
    static std::array<Entry, 8> cache{};
    static std::size_t nextSlot = 0U;
    const int64_t now = esp_timer_get_time();
    for (auto &e : cache) {
        if (std::strcmp(e.name, name) == 0 && (now - e.checkedUs) < 3000000LL) {
            return e.exists;
        }
    }
    const bool ok = mediaFileExists(name);
    for (auto &e : cache) {
        if (std::strcmp(e.name, name) == 0 || e.name[0] == '\0') {
            std::snprintf(e.name, sizeof(e.name), "%s", name);
            e.exists = ok;
            e.checkedUs = now;
            return ok;
        }
    }
    auto &victim = cache[nextSlot % cache.size()];
    ++nextSlot;
    std::snprintf(victim.name, sizeof(victim.name), "%s", name);
    victim.exists = ok;
    victim.checkedUs = now;
    return ok;
}

bool cachedMediaStorageInfo(std::size_t &total, std::size_t &used)
{
    static bool hasCached = false;
    static bool cachedOk = false;
    static std::size_t cachedTotal = 0U;
    static std::size_t cachedUsed = 0U;
    static int64_t checkedUs = 0;
    const int64_t now = esp_timer_get_time();
    if (hasCached && (now - checkedUs) < 3000000LL) {
        total = cachedTotal;
        used = cachedUsed;
        return cachedOk;
    }
    cachedOk = mediaStorageInfo(cachedTotal, cachedUsed);
    hasCached = true;
    checkedUs = now;
    total = cachedTotal;
    used = cachedUsed;
    return cachedOk;
}

void renderMediaPage()
{
    const AppState state = copyAppState();
    char rows[6][56]{};
    const bool gif = cachedMediaFileExists(state.settings.mediaGifFile);
    const bool bmp = cachedMediaFileExists(state.settings.mediaBmpFile);
    char gifName[16]{};
    char bmpName[16]{};
    char viewText[32]{};
    char startText[32]{};
    mediaFileShortLabel(state.settings.mediaGifFile, gifName, sizeof(gifName));
    mediaFileShortLabel(state.settings.mediaBmpFile, bmpName, sizeof(bmpName));
    mediaSourceLabel(mediaSourceFromSetting(state.settings.mediaSource), state, viewText, sizeof(viewText));
    if (mediaSourceFromSetting(state.settings.bootMediaSource) == MediaPreviewSource::UploadedGif) {
        if (cachedMediaFileExists(state.settings.bootMediaGifFile)) {
            char name[16]{};
            mediaFileShortLabel(state.settings.bootMediaGifFile, name, sizeof(name));
            std::snprintf(startText, sizeof(startText), "GIF %s", name);
        } else {
            std::snprintf(startText, sizeof(startText), "GIF NONE");
        }
    } else if (mediaSourceFromSetting(state.settings.bootMediaSource) == MediaPreviewSource::UploadedBmp) {
        if (cachedMediaFileExists(state.settings.bootMediaBmpFile)) {
            char name[16]{};
            mediaFileShortLabel(state.settings.bootMediaBmpFile, name, sizeof(name));
            std::snprintf(startText, sizeof(startText), "BMP %s", name);
        } else {
            std::snprintf(startText, sizeof(startText), "BMP NONE");
        }
    } else {
        mediaFileSourceLabel(mediaSourceFromSetting(state.settings.bootMediaSource),
                             state.settings.bootMediaGifFile,
                             state.settings.bootMediaBmpFile,
                             startText,
                             sizeof(startText));
    }

    std::snprintf(rows[0], sizeof(rows[0]), "VIEW|%s", viewText);
    std::snprintf(rows[1], sizeof(rows[1]), "GIF|%s", gif ? gifName : "NONE");
    std::snprintf(rows[2], sizeof(rows[2]), "BMP|%s", bmp ? bmpName : "NONE");
    std::snprintf(rows[3], sizeof(rows[3]), "BOOT|%s", state.settings.bootMediaEnabled ? "ON" : "OFF");
    std::snprintf(rows[4], sizeof(rows[4]), "START|%s", startText);
    std::snprintf(rows[5], sizeof(rows[5]), "BACK|%s", pageName(g_mediaParent));

    const std::uint8_t start = windowStartIndex(ScreenPage::Media);
    const std::uint8_t visible = visibleWindowRows(ScreenPage::Media);
    for (std::uint8_t slot = 0U; slot < visible; ++slot) {
        const std::uint8_t index = static_cast<std::uint8_t>(start + slot);
        showRow(slot, rows[index], g_menuIndex == index, index != 4U, index);
    }
    for (std::uint8_t slot = visible; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
}

void renderMediaPreviewPage()
{
    showMediaPreview();
    lv_obj_move_foreground(g_mediaFrame);

    setObjPosIfChanged(g_mediaFrame, 0, 0);
    setObjSizeIfChanged(g_mediaFrame, kDisplayWidth, kDisplayHeight);
    lv_obj_set_style_bg_color(g_mediaFrame, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_border_width(g_mediaFrame, 0, 0);
    lv_obj_set_style_radius(g_mediaFrame, 0, 0);
    if (g_mediaImage != nullptr) {
        setObjPosIfChanged(g_mediaImage, 0, 0);
        setObjSizeIfChanged(g_mediaImage, kDisplayWidth, kDisplayHeight);
        lv_image_set_inner_align(g_mediaImage, LV_IMAGE_ALIGN_CONTAIN);
    }
#if LV_USE_GIF
    if (g_mediaGif != nullptr) {
        setObjPosIfChanged(g_mediaGif, 0, 0);
        setObjSizeIfChanged(g_mediaGif, kDisplayWidth, kDisplayHeight);
    }
#endif
    if (g_mediaText != nullptr) {
        setObjHiddenIfChanged(g_mediaText, true);
    }
}

void playBootMediaIfEnabled()
{
    if (g_startupBootMediaHandled) {
        return;
    }
    g_startupBootMediaHandled = true;
    const AppState state = copyAppState();
    if (g_flushErrors > 0U) {
        static_cast<void>(g_lcd.init());
    }
    const std::uint8_t bootBrightness = (state.settings.brightness > 0U) ? state.settings.brightness : 10U;
    if (!state.settings.bootMediaEnabled) {
        g_startupUiHidden = false;
        withAppState([](AppState &s) {
            s.page = ScreenPage::MainMenu;
            s.settings.page = ScreenPage::MainMenu;
        });
        g_menuIndex = g_statusMenuIndex & 3U;
        styleScreen();
        rebuildUi();
        lv_refr_now(nullptr);
        fadeInDisplayBrightness(bootBrightness);
        return;
    }

    if (g_appliedBrightness != 0U) {
        applyDisplayBrightness(0U);
    }
    g_bootPreviewActive = true;
    g_mediaPreview = mediaSourceFromSetting(state.settings.bootMediaSource);
    if (!mediaPreviewAvailable(g_mediaPreview)) {
        ESP_LOGW(kTag,
                 "boot media unavailable source=%u gif=%s bmp=%s",
                 static_cast<unsigned>(state.settings.bootMediaSource),
                 state.settings.bootMediaGifFile,
                 state.settings.bootMediaBmpFile);
        g_bootPreviewActive = false;
        g_startupUiHidden = false;
        withAppState([](AppState &s) {
            s.page = ScreenPage::MainMenu;
            s.settings.page = ScreenPage::MainMenu;
        });
        g_menuIndex = g_statusMenuIndex & 3U;
        styleScreen();
        rebuildUi();
        lv_refr_now(nullptr);
        fadeInDisplayBrightness(bootBrightness);
        return;
    }
    renderMediaPreviewPage();
    lv_refr_now(nullptr);
    fadeInDisplayBrightness(bootBrightness);
    std::int64_t lastBootMediaTickUs = esp_timer_get_time();
    for (int i = 0; i < 80; ++i) {
        updateBuiltinMediaAnimation();
        tickLvglElapsed(lastBootMediaTickUs);
        g_lvglPort.taskHandler();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    hideMediaObjects();
    g_mediaPreview = MediaPreviewSource::Auto;
    g_bootPreviewActive = false;
    g_startupUiHidden = false;
    withAppState([](AppState &s) {
        s.page = ScreenPage::MainMenu;
        s.settings.page = ScreenPage::MainMenu;
    });
    g_menuIndex = g_statusMenuIndex & 3U;
    styleScreen();
    rebuildUi();
    lv_refr_now(nullptr);
}

void renderAboutInfoPage(const AppState &state)
{
    char homeIp[20]{};
    char uptime[16]{};
    std::size_t total = 0U;
    std::size_t used = 0U;
    const bool storageOk = cachedMediaStorageInfo(total, used);
    formatHomeIp(state.ip, homeIp, sizeof(homeIp));
    formatCount(uptime, sizeof(uptime), static_cast<std::uint32_t>(esp_timer_get_time() / 1000000LL));
    const esp_app_desc_t *appDesc = esp_app_get_description();
    const char *fwVersion = (appDesc != nullptr && appDesc->version[0] != '\0') ? appDesc->version : "1.0.0";

    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    ensureFixedRows();
    char fsVal[32]{};
    std::snprintf(fsVal, sizeof(fsVal), "%s %luK", storageOk ? "OK" : "NO", static_cast<unsigned long>(used / 1024U));
    char upVal[32]{};
    std::snprintf(upVal, sizeof(upVal), "%sS", uptime);
    const char *titles[5] = {"FW", "IP", "FS", "UP", "BACK"};
    const char *vals[5] = {fwVersion, homeIp, fsVal, upVal, ""};
    const char *sufs[5] = {"", "", "", "", navLeft()};
    const std::uint8_t start = windowStartIndex(ScreenPage::AboutInfo);
    for (int slot = 0; slot < 4; ++slot) {
        const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
        setFixedRow(slot, titles[item], vals[item], g_menuIndex == item, sufs[item]);
    }
    if (g_fixedRows[4].box != nullptr) {
        setObjHiddenIfChanged(g_fixedRows[4].box, true);
    }
    (void)total;
}

void renderStylePage(const AppState &state)
{
    for (int slot = 0; slot < kVisibleRows; ++slot) {
        hideRow(slot);
    }
    if (g_editMode == EditMode::ThemePreview) {
        hideHomeRows();
        hideFixedRows();
        hideBrightBar();
        if (g_focusPill != nullptr) setObjHiddenIfChanged(g_focusPill, true);
        if (g_themePreviewCard != nullptr) {
            const auto pal = uiPalette(g_previewCurrentTheme);
            setObjHiddenIfChanged(g_themePreviewCard, false);
            lv_obj_set_style_bg_color(g_themePreviewCard, lv_color_hex(pal.panelBg), 0);
            if (g_themePreviewName != nullptr) {
                lv_obj_set_style_text_color(g_themePreviewName, lv_color_hex(pal.titleFg), 0);
                setLabelTextIfChanged(g_themePreviewName, themeName(g_previewCurrentTheme));
            }
            if (g_themePreviewIdx != nullptr) {
                char idxText[12]{};
                std::snprintf(idxText, sizeof(idxText), "%u/%u",
                              static_cast<unsigned>(static_cast<std::uint8_t>(g_previewCurrentTheme) + 1U),
                              static_cast<unsigned>(kUiThemeCount));
                lv_obj_set_style_text_color(g_themePreviewIdx, lv_color_hex(pal.accentHex), 0);
                setLabelTextIfChanged(g_themePreviewIdx, idxText);
            }
            if (g_themePreviewSample != nullptr) {
                lv_obj_set_style_bg_color(g_themePreviewSample, lv_color_hex(pal.selBgHex), 0);
            }
            if (g_themePreviewSampleTitle != nullptr) {
                lv_obj_set_style_text_color(g_themePreviewSampleTitle, lv_color_hex(pal.titleFg), 0);
            }
            if (g_themePreviewSampleVal != nullptr) {
                lv_obj_set_style_text_color(g_themePreviewSampleVal, lv_color_hex(pal.accentHex), 0);
            }
            if (g_themePreviewHint != nullptr) {
                lv_obj_set_style_text_color(g_themePreviewHint, lv_color_hex(pal.subFg), 0);
            }
        }
        return;
    }
    hideThemePreview();
    ensureFixedRows();
    const std::uint8_t shownAnim = (g_editMode == EditMode::Animation) ? g_editAnimation : state.settings.animation;
    const std::uint8_t shownBright = (g_editMode == EditMode::Brightness) ? g_editBrightness : state.settings.brightness;
    const std::uint8_t shownIdle = (g_editMode == EditMode::IdleTimeout) ? g_editIdleSec : state.settings.idleTimeoutSec;
    char animVal[16]{};
    if (shownAnim == 0U) {
        std::snprintf(animVal, sizeof(animVal), "Off");
    } else {
        std::snprintf(animVal, sizeof(animVal), "%u%%", static_cast<unsigned>(shownAnim));
    }
    char brightVal[16]{};
    std::snprintf(brightVal, sizeof(brightVal), "%u%%", static_cast<unsigned>(shownBright));
    char idleVal[16]{};
    if (shownIdle == 0U) {
        std::snprintf(idleVal, sizeof(idleVal), "Off");
    } else {
        std::snprintf(idleVal, sizeof(idleVal), "%us", static_cast<unsigned>(shownIdle));
    }
    const std::uint8_t start = windowStartIndex(ScreenPage::Style);
    const std::uint8_t visible = visibleWindowRows(ScreenPage::Style);
    const auto pal = uiPalette(g_activeTheme);
    int brightSlot = -1;
    for (std::uint8_t slot = 0U; slot < visible; ++slot) {
        const auto rowId = static_cast<StyleRowId>(start + slot);
        const bool selected = (g_menuIndex == static_cast<std::uint8_t>(rowId));
        bool editingThis = false;
        switch (rowId) {
        case StyleRowId::Theme:
            setFixedRow(slot, "Theme", themeName(state.settings.theme), selected, navRight());
            break;
        case StyleRowId::Bright:
            editingThis = (g_editMode == EditMode::Brightness);
            setFixedRow(slot, "Bright", brightVal, selected, editingThis ? "" : navRight());
            brightSlot = static_cast<int>(slot);
            break;
        case StyleRowId::Motion:
            editingThis = (g_editMode == EditMode::Animation);
            setFixedRow(slot, "Motion", animVal, selected, editingThis ? "" : navRight());
            break;
        case StyleRowId::Idle:
            editingThis = (g_editMode == EditMode::IdleTimeout);
            setFixedRow(slot, "Idle", idleVal, selected, editingThis ? "" : navRight());
            break;
        case StyleRowId::Back:
        default:
            setFixedRow(slot, "Back", "", selected, navLeft());
            break;
        }
        if (editingThis && g_fixedRows[slot].value != nullptr) {
            lv_obj_set_style_text_color(g_fixedRows[slot].value, lv_color_hex(pal.accentHex), 0);
        }
    }
    for (std::size_t i = visible; i < g_fixedRows.size(); ++i) {
        if (g_fixedRows[i].box != nullptr) {
            setObjHiddenIfChanged(g_fixedRows[i].box, true);
        }
    }
    if (brightSlot >= 0 && g_brightBarTrack != nullptr && g_brightBarFill != nullptr && g_fixedRows[brightSlot].box != nullptr) {
        if (lv_obj_get_parent(g_brightBarTrack) != g_fixedRows[brightSlot].box) {
            lv_obj_set_parent(g_brightBarTrack, g_fixedRows[brightSlot].box);
        }
        setObjHiddenIfChanged(g_brightBarTrack, false);
        setObjPosIfChanged(g_brightBarTrack, 6, kHomeRowH - 5);
        setObjSizeIfChanged(g_brightBarTrack, kHomeRowW - 24, 3);
        lv_obj_set_style_bg_color(g_brightBarTrack, lv_color_hex(pal.scrollTrack), 0);
        const int fillW = std::max(4, ((kHomeRowW - 24) * static_cast<int>(shownBright)) / 100);
        setObjSizeIfChanged(g_brightBarFill, fillW, 3);
        lv_obj_set_style_bg_color(g_brightBarFill, lv_color_hex(pal.accentHex), 0);
        lv_obj_move_foreground(g_brightBarTrack);
    } else {
        hideBrightBar();
    }
}

void syncThemeChrome(ScreenPage page, bool)
{
    const AppState st = copyAppState();
    const UiTheme targetTheme = (g_editMode == EditMode::ThemePreview) ? g_previewCurrentTheme : st.settings.theme;
    const bool light = !isDarkTheme(targetTheme);
    const bool themeChanged = (targetTheme != g_activeTheme) || (light != g_activeLightTheme);
    g_activeTheme = targetTheme;
    g_activeLightTheme = light;
    g_activeThemePage = page;
    if (themeChanged) {
        for (auto &row : g_rows) {
            row.styleValid = false;
        }
        for (auto &row : g_fixedRows) {
            row.styled = false;
        }
        for (auto &row : g_ipRows) {
            row.styled = false;
        }
    }
    const auto pal = uiPalette(targetTheme);
    const bool mediaPreviewPage = (page == ScreenPage::MediaPreview);
    const bool statusPage = (page == ScreenPage::Status);
    const std::uint32_t accentHex = pal.accentHex;
    const std::uint32_t pillBgHex = pal.selBgHex;
    if (g_screen != nullptr) {
        lv_obj_set_style_bg_color(g_screen, lv_color_hex(pal.screenBg), 0);
    }
    if (g_panel != nullptr) {
        lv_obj_set_style_bg_color(g_panel, lv_color_hex(pal.panelBg), 0);
    }
    if (g_titleAccentBar != nullptr) {
        setObjHiddenIfChanged(g_titleAccentBar, true);
    }
    if (g_title != nullptr) {
        setObjPosIfChanged(g_title, 6, 2);
        lv_obj_set_style_text_color(g_title, lv_color_hex(pal.titleFg), 0);
    }
    if (g_titleLine != nullptr) {
        lv_obj_set_style_bg_color(g_titleLine, lv_color_hex(pal.headerLine), 0);
    }
    if (g_pageBadge != nullptr) {
        lv_obj_set_style_bg_color(g_pageBadge, lv_color_hex(pillBgHex), 0);
        lv_obj_set_style_text_color(g_pageBadge, lv_color_hex(accentHex), 0);
    }
    auto styleNet = [&](lv_obj_t *ind) {
        if (ind == nullptr) return;
        lv_obj_set_style_bg_color(ind, lv_color_hex(pal.badgeOffBg), 0);
        lv_obj_set_style_text_color(ind, lv_color_hex(pal.badgeOffFg), 0);
        lv_obj_set_style_bg_color(ind, lv_color_hex(pal.badgeOnBg), LV_STATE_CHECKED);
        lv_obj_set_style_text_color(ind, lv_color_hex(pal.badgeOnFg), LV_STATE_CHECKED);
    };
    styleNet(g_apIndicator);
    styleNet(g_staIndicator);
    if (g_scrollTrack != nullptr) {
        lv_obj_set_style_bg_color(g_scrollTrack, lv_color_hex(pal.scrollTrack), 0);
    }
    if (g_scrollThumb != nullptr) {
        lv_obj_set_style_bg_color(g_scrollThumb, lv_color_hex(accentHex), 0);
    }
    auto stylePeek = [&](lv_obj_t *card, lv_obj_t *ico) {
        if (card != nullptr) {
            lv_obj_set_style_bg_color(card, lv_color_hex(pal.peekBg), 0);
            lv_obj_set_style_border_color(card, lv_color_hex(pal.peekBorder), 0);
        }
        if (ico != nullptr) {
            lv_obj_set_style_text_color(ico, lv_color_hex(pal.peekIcon), 0);
        }
    };
    stylePeek(g_wheelLeftPeek, g_wheelLeftIcon);
    stylePeek(g_wheelRightPeek, g_wheelRightIcon);
}

void syncFocusPill(ScreenPage page, bool animate)
{
    if (g_focusPill == nullptr) {
        return;
    }
    if (page == ScreenPage::Status || page == ScreenPage::MainMenu ||
        page == ScreenPage::Pinout || page == ScreenPage::MediaPreview ||
        g_editMode == EditMode::ThemePreview ||
        (page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None)) {
        setObjHiddenIfChanged(g_focusPill, true);
        return;
    }
    const std::uint8_t start = windowStartIndex(page);
    const std::uint8_t slot = (g_menuIndex >= start) ? static_cast<std::uint8_t>(g_menuIndex - start) : 0U;
    if (page == ScreenPage::CommHub || page == ScreenPage::ToolHub ||
        page == ScreenPage::InfoOta || page == ScreenPage::Ota ||
        page == ScreenPage::AboutInfo || page == ScreenPage::Style) {
        moveFocusPill(kHomeRowX, kHomeRowY + static_cast<int>(slot) * kHomeRowStepY, kHomeRowW, kHomeRowH, animate);
        return;
    }
    if (page == ScreenPage::Ip) {
        moveFocusPill(kIpRowX, ipPanelYForSlot(static_cast<int>(slot)), kIpRowW, 28, animate);
        return;
    }
    const bool dedicatedEditRows =
        (page == ScreenPage::Uart && g_editMode == EditMode::Baud) ||
        (page == ScreenPage::Can && ((g_editMode == EditMode::CanNominal) || (g_editMode == EditMode::CanData)));
    if (dedicatedEditRows) {
        setObjHiddenIfChanged(g_focusPill, true);
        return;
    }
    if (slot < kVisibleRows && g_rows[slot].box != nullptr && !lv_obj_has_flag(g_rows[slot].box, LV_OBJ_FLAG_HIDDEN)) {
        moveFocusPill(g_rows[slot].baseX, g_rows[slot].baseY, g_rows[slot].width, g_rows[slot].height, animate);
    } else {
        setObjHiddenIfChanged(g_focusPill, true);
    }
}

void refreshSelectionOnly()
{
    if (g_screen == nullptr || copyAppState().page == ScreenPage::MediaPreview) {
        g_selectionOnlyDirty = false;
        return;
    }
    const AppState state = copyAppState();
    syncThemeChrome(state.page, state.settings.lightTheme);
    const bool dedicatedEditRows =
        (state.page == ScreenPage::Uart && g_editMode == EditMode::Baud) ||
        (state.page == ScreenPage::Can && ((g_editMode == EditMode::CanNominal) || (g_editMode == EditMode::CanData)));
    if (state.page == ScreenPage::Status) {
        renderStatusPage(state);
    } else if (state.page == ScreenPage::MainMenu) {
        renderMainMenuPage(state);
    } else if (state.page == ScreenPage::Ip) {
        renderIpPage(state);
    } else if (state.page == ScreenPage::CommHub) {
        renderCommHubPage(state);
    } else if (state.page == ScreenPage::ToolHub) {
        renderToolHubPage(state);
    } else if (state.page == ScreenPage::Style) {
        renderStylePage(state);
    } else if (state.page == ScreenPage::Ota) {
        renderOtaStatusPage(state);
    } else if (state.page == ScreenPage::InfoOta) {
        renderOtaPage(state);
    } else if (state.page == ScreenPage::AboutInfo) {
        renderAboutInfoPage(state);
    } else if (dedicatedEditRows) {
        if (state.page == ScreenPage::Can) {
            renderCanPage(state);
        } else {
            renderUartPage(state);
        }
    } else if (state.page == ScreenPage::Wifi) {
        renderWifiPage(state);
    } else if (state.page == ScreenPage::Uart) {
        renderUartPage(state);
    } else if (state.page == ScreenPage::Can) {
        renderCanPage(state);
    } else if (state.page == ScreenPage::Data) {
        renderDataPage(state);
    } else if (state.page == ScreenPage::Pinout) {
        renderPinPage();
    } else if (state.page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None) {
        renderMediaPage();
        renderMediaDeleteModal();
    } else {
        const std::uint8_t visible = visibleWindowRows(state.page);
        const std::uint8_t start = windowStartIndex(state.page);
        for (std::uint8_t slot = 0U; slot < visible && slot < kVisibleRows; ++slot) {
            const std::uint8_t item = static_cast<std::uint8_t>(start + slot);
            const bool selected = item == g_menuIndex;
            auto &row = g_rows[slot];
            if (row.box == nullptr || lv_obj_has_flag(row.box, LV_OBJ_FLAG_HIDDEN)) {
                continue;
            }
            applyRowChrome(row, selected, state.page == ScreenPage::Status);
            moveRowForegroundOnNewSelection(row, selected);
            row.selected = selected;
        }
    }
    const std::uint8_t count = rowCount(state.page);
    if (g_pageBadge != nullptr && count > 0U && state.page != ScreenPage::Status &&
        state.page != ScreenPage::MainMenu && !dedicatedEditRows && g_editMode != EditMode::ThemePreview) {
        char badge[12]{};
        std::snprintf(badge, sizeof(badge), "%u/%u", static_cast<unsigned>(g_menuIndex + 1U), static_cast<unsigned>(count));
        setLabelTextIfChanged(g_pageBadge, badge);
    }
    updateScrollIndicator(state.page);
    syncFocusPill(state.page, true);
    g_forceSelectionBounce = false;
    g_selectionBounceFromValid = false;
    g_selectionOnlyDirty = false;
}

void rebuildUi()
{
    if (g_screen == nullptr) {
        return;
    }
    ensureRows();
    ensureHomeRows();
    hideMediaObjects();

    const AppState state = copyAppState();
    if (state.page != ScreenPage::Status && state.page != ScreenPage::MainMenu) {
        hideHomeRows();
        hideWheelObjects();
    }
    if (state.page != ScreenPage::Ip) {
        hideIpRows();
    }
    if ((state.page != ScreenPage::CommHub) && (state.page != ScreenPage::ToolHub) &&
        (state.page != ScreenPage::InfoOta) && (state.page != ScreenPage::Style) &&
        (state.page != ScreenPage::Ota) && (state.page != ScreenPage::AboutInfo)) {
        hideFixedRows();
    }
    const bool dedicatedEditRows =
        (state.page == ScreenPage::Uart && g_editMode == EditMode::Baud) ||
        (state.page == ScreenPage::Can && ((g_editMode == EditMode::CanNominal) || (g_editMode == EditMode::CanData)));
    if (!dedicatedEditRows) {
        hideUartEditRows();
    }
    const bool pageChanged = (state.page != g_lastRenderedPage);
    if (pageChanged) {
        slide.frame = 0;
        slide.pending = slide.valid && state.settings.animation &&
                        state.page != ScreenPage::MediaPreview && g_lastRenderedPage != ScreenPage::MediaPreview;
        if (slide.pending) {
            std::memcpy(slide.previous, slide.current, kPageBytes);
            slide.back = (pageDepth(state.page) < pageDepth(g_lastRenderedPage));
            slide.horizontal = true;
            slide.keepHeader = false;
        }
        lv_obj_invalidate(g_screen);
    }
    if (pageChanged || (state.page == ScreenPage::MediaPreview)) {
        for (int i = 0; i < kVisibleRows; ++i) {
            hideRow(i);
        }
    }
    const std::uint8_t count = rowCount(state.page);
    if (state.page != ScreenPage::Ip && !dedicatedEditRows) {
        layoutPageRows(state.page);
    }
    if (g_menuIndex >= count) {
        g_menuIndex = 0U;
    }

    char title[32]{};
    std::snprintf(title, sizeof(title), "%s", pageName(state.page));
    setLabelTextIfChanged(g_title, title);
    if (g_pageBadge != nullptr) {
        char badge[12]{};
        const std::uint8_t visibleCount = (count == 0U) ? 1U : count;
        std::snprintf(badge, sizeof(badge), "%u/%u", static_cast<unsigned>(g_menuIndex + 1U), static_cast<unsigned>(visibleCount));
        setLabelTextIfChanged(g_pageBadge, badge);
    }
    const bool mediaPreviewPage = state.page == ScreenPage::MediaPreview;
    const bool pinoutPage = state.page == ScreenPage::Pinout;
    const bool statusPage = (state.page == ScreenPage::Status) || (state.page == ScreenPage::MainMenu);
    const bool digitEditPage = (g_editMode == EditMode::Baud) || (g_editMode == EditMode::CanNominal) || (g_editMode == EditMode::CanData);
    const bool themePreview = (g_editMode == EditMode::ThemePreview);
    syncThemeChrome(state.page, state.settings.lightTheme);
    if (statusPage || mediaPreviewPage) {
        if (g_apIndicator) setObjHiddenIfChanged(g_apIndicator, true);
        if (g_staIndicator) setObjHiddenIfChanged(g_staIndicator, true);
    } else {
        updateHomeNetIndicators(state);
    }
    setObjHiddenIfChanged(g_panel, mediaPreviewPage);
    setObjHiddenIfChanged(g_title, mediaPreviewPage || statusPage);
    setObjHiddenIfChanged(g_pageBadge, mediaPreviewPage || pinoutPage || statusPage || digitEditPage || themePreview);
    if (g_titleLine != nullptr) {
        setObjHiddenIfChanged(g_titleLine, mediaPreviewPage || pinoutPage || statusPage);
    }
    if (!digitEditPage) hideDigitEditor();
    if (!themePreview) hideThemePreview();
    if (state.page != ScreenPage::Style || themePreview) hideBrightBar();
    updateSplitLine(false);
    if (state.page != ScreenPage::Media && g_mediaDeleteModal != nullptr) {
        setObjHiddenIfChanged(g_mediaDeleteModal, true);
    }
    if (state.page != ScreenPage::Pinout) {
        hidePinoutDiagram();
    }

    switch (state.page) {
    case ScreenPage::Status:
        renderStatusPage(state);
        break;
    case ScreenPage::MainMenu:
        renderMainMenuPage(state);
        break;
    case ScreenPage::Wifi:
        renderWifiPage(state);
        break;
    case ScreenPage::Uart:
        renderUartPage(state);
        break;
    case ScreenPage::Data:
        renderDataPage(state);
        break;
    case ScreenPage::Ip:
        renderIpPage(state);
        break;
    case ScreenPage::Can:
        renderCanPage(state);
        break;
    case ScreenPage::Pinout:
        renderPinPage();
        break;
    case ScreenPage::CommHub:
        renderCommHubPage(state);
        break;
    case ScreenPage::ToolHub:
        renderToolHubPage(state);
        break;
    case ScreenPage::InfoOta:
        renderOtaPage(state);
        break;
    case ScreenPage::Ota:
        renderOtaStatusPage(state);
        break;
    case ScreenPage::Media:
        renderMediaPage();
        break;
    case ScreenPage::AboutInfo:
        renderAboutInfoPage(state);
        break;
    case ScreenPage::Style:
        renderStylePage(state);
        break;
    case ScreenPage::MediaPreview:
        renderMediaPreviewPage();
        break;
    }
    updateScrollIndicator(state.page);
    syncFocusPill(state.page, !pageChanged);
    if (state.page == ScreenPage::Media) {
        renderMediaDeleteModal();
    }
    g_lastRenderedPage = state.page;
    g_selectionOnlyDirty = false;
    g_forceSelectionBounce = false;
    g_selectionBounceFromValid = false;

    if (g_listMotion) {
        g_listMotion = false;
        animateListMotion(g_lastMoveDirection);
    }
    g_pageTransition = false;
}

void handleEvent(UiEvent event)
{
    g_lastUserInputUs = esp_timer_get_time();
    AppState state = copyAppState();

    if (g_editMode != EditMode::None) {
        switch (event) {
        case UiEvent::Pinout:
            leaveEditMode();
            setPage(ScreenPage::Pinout);
            break;
        case UiEvent::SystemMenu:
            leaveEditMode();
            setPage(ScreenPage::Status);
            break;
        case UiEvent::Next:
            if (g_editMode == EditMode::Baud) {
                adjustBaudEdit(1);
            } else if (g_editMode == EditMode::UdpIp || g_editMode == EditMode::ApIp) {
                adjustIpEdit(1);
            } else if (g_editMode == EditMode::UdpLocalPort || g_editMode == EditMode::UdpRemotePort) {
                adjustPortEdit(1);
            } else if (g_editMode == EditMode::CanNominal) {
                adjustCanRateEdit(1);
            } else if (g_editMode == EditMode::CanData) {
                adjustCanRateEdit(1);
            } else if (g_editMode == EditMode::Animation) {
                g_editAnimation = nextAnimationStep(g_editAnimation, 1);
            } else if (g_editMode == EditMode::Brightness) {
                g_editBrightness = nextBrightnessStep(g_editBrightness, 1);
                applyDisplayBrightness(g_editBrightness);
            } else if (g_editMode == EditMode::IdleTimeout) {
                g_editIdleSec = nextIdleTimeoutSec(g_editIdleSec, 1);
            } else if (g_editMode == EditMode::ThemePreview) {
                const std::uint8_t nextIdx = static_cast<std::uint8_t>((static_cast<std::uint8_t>(g_previewCurrentTheme) + 1U) % kUiThemeCount);
                g_previewCurrentTheme = static_cast<UiTheme>(nextIdx);
            }
            break;
        case UiEvent::Prev:
            if (g_editMode == EditMode::Baud) {
                adjustBaudEdit(-1);
            } else if (g_editMode == EditMode::UdpIp || g_editMode == EditMode::ApIp) {
                adjustIpEdit(-1);
            } else if (g_editMode == EditMode::UdpLocalPort || g_editMode == EditMode::UdpRemotePort) {
                adjustPortEdit(-1);
            } else if (g_editMode == EditMode::CanNominal) {
                adjustCanRateEdit(-1);
            } else if (g_editMode == EditMode::CanData) {
                adjustCanRateEdit(-1);
            } else if (g_editMode == EditMode::Animation) {
                g_editAnimation = nextAnimationStep(g_editAnimation, -1);
            } else if (g_editMode == EditMode::Brightness) {
                g_editBrightness = nextBrightnessStep(g_editBrightness, -1);
                applyDisplayBrightness(g_editBrightness);
            } else if (g_editMode == EditMode::IdleTimeout) {
                g_editIdleSec = nextIdleTimeoutSec(g_editIdleSec, -1);
            } else if (g_editMode == EditMode::ThemePreview) {
                const std::uint8_t curIdx = static_cast<std::uint8_t>(g_previewCurrentTheme);
                const std::uint8_t prevIdx = (curIdx == 0U) ? (kUiThemeCount - 1U) : static_cast<std::uint8_t>(curIdx - 1U);
                g_previewCurrentTheme = static_cast<UiTheme>(prevIdx);
            }
            break;
        case UiEvent::Field:
            if (g_editMode == EditMode::Baud) {
                g_editDigit = static_cast<std::uint8_t>((g_editDigit + 1U) % kBaudEditDigits);
            } else if (g_editMode == EditMode::UdpIp || g_editMode == EditMode::ApIp) {
                g_editOctet = static_cast<std::uint8_t>((g_editOctet + 1U) % 4U);
            } else if (g_editMode == EditMode::UdpLocalPort || g_editMode == EditMode::UdpRemotePort) {
                g_editDigit = static_cast<std::uint8_t>((g_editDigit + 1U) % 5U);
            } else if (g_editMode == EditMode::CanNominal || g_editMode == EditMode::CanData) {
                g_editDigit = static_cast<std::uint8_t>((g_editDigit + 1U) % kBaudEditDigits);
            }
            break;
        case UiEvent::Enter:
            if (g_editMode == EditMode::ThemePreview) {
                if (g_previewCurrentTheme != state.settings.theme) {
                    const UiTheme chosen = g_previewCurrentTheme;
                    withAppState([chosen](AppState &s) {
                        s.settings.theme = chosen;
                        s.settings.lightTheme = !isDarkTheme(chosen);
                    });
                    requestSaveAppSettings();
                }
                leaveEditMode();
            } else {
                commitEdit();
            }
            break;
        case UiEvent::Back:
            if (g_editMode == EditMode::ThemePreview) {
                g_previewCurrentTheme = g_previewOriginalTheme;
            }
            leaveEditMode();
            break;
        }
        markUiDirty();
        return;
    }

    switch (event) {
    case UiEvent::Pinout:
        setPage(ScreenPage::Pinout);
        break;
    case UiEvent::SystemMenu:
        setPage(ScreenPage::Status);
        break;
    case UiEvent::Back:
        if (state.page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None) {
            g_mediaDeleteTarget = MediaDeleteTarget::None;
            g_mediaDeleteConfirmOk = true;
        } else if (state.page == ScreenPage::MediaPreview) {
            setPage(ScreenPage::Media);
        } else if (state.page == ScreenPage::Media) {
            setPage(g_mediaParent);
        } else if (state.page == ScreenPage::Pinout) {
            setPage(g_pinoutParent);
        } else if ((state.page == ScreenPage::Wifi) || (state.page == ScreenPage::Uart) ||
                   (state.page == ScreenPage::Can) || (state.page == ScreenPage::Data)) {
            setPage(ScreenPage::CommHub);
        } else if (state.page == ScreenPage::Ota) {
            setPage(g_otaParent);
        } else if ((state.page == ScreenPage::AboutInfo) || (state.page == ScreenPage::Style)) {
            setPage(ScreenPage::InfoOta);
        } else if (state.page == ScreenPage::MainMenu || state.page == ScreenPage::Status) {
            setPage(ScreenPage::Status);
        } else {
            setPage(ScreenPage::MainMenu);
        }
        break;
    case UiEvent::Field:
    if (state.page == ScreenPage::Status) {
            setPage(ScreenPage::Ip);
        } else if (state.page == ScreenPage::Media && g_menuIndex == 0U) {
            const auto source = mediaSourceFromSetting(state.settings.mediaSource);
            if (source == MediaPreviewSource::UploadedGif) {
                cycleViewMediaFile(MediaFileKind::Gif, 1);
                markUiDirty();
            } else if (source == MediaPreviewSource::UploadedBmp) {
                cycleViewMediaFile(MediaFileKind::Bmp, 1);
                markUiDirty();
            }
        } else if (state.page == ScreenPage::Media && g_menuIndex == 1U) {
            if (mediaFileExists(state.settings.mediaGifFile)) {
                g_mediaDeleteTarget = MediaDeleteTarget::Gif;
                g_mediaDeleteConfirmOk = true;
                markUiDirty();
            }
        } else if (state.page == ScreenPage::Media && g_menuIndex == 2U) {
            if (mediaFileExists(state.settings.mediaBmpFile)) {
                g_mediaDeleteTarget = MediaDeleteTarget::Bmp;
                g_mediaDeleteConfirmOk = true;
                markUiDirty();
            }
        } else if (state.page == ScreenPage::Media && g_menuIndex == 4U) {
            cycleSelectedBootMediaFile();
            markUiDirty();
        } else if (state.page == ScreenPage::Style) {
            const auto rowId = static_cast<StyleRowId>(g_menuIndex);
            if (rowId == StyleRowId::Theme) {
                g_previewOriginalTheme = state.settings.theme;
                g_previewCurrentTheme = state.settings.theme;
                g_editMode = EditMode::ThemePreview;
                markUiDirty();
            } else if (rowId == StyleRowId::Bright) {
                g_origBrightness = state.settings.brightness;
                g_editBrightness = g_origBrightness;
                g_editMode = EditMode::Brightness;
            } else if (rowId == StyleRowId::Motion) {
                g_origAnimation = state.settings.animation;
                g_editAnimation = g_origAnimation;
                g_editMode = EditMode::Animation;
            } else if (rowId == StyleRowId::Idle) {
                g_origIdleSec = state.settings.idleTimeoutSec;
                g_editIdleSec = g_origIdleSec;
                g_editMode = EditMode::IdleTimeout;
            }
        } else if (state.page == ScreenPage::Uart && g_menuIndex == 1U) {
            beginBaudEdit(state.settings.uartBaud);
        } else if (state.page == ScreenPage::Ip && g_menuIndex == 0U) {
            beginIpEdit(EditMode::UdpIp, state.settings.udpRemoteIp);
        } else if (state.page == ScreenPage::Ip && g_menuIndex == 1U) {
            beginPortEdit(EditMode::UdpLocalPort, state.settings.udpLocalPort);
        } else if (state.page == ScreenPage::Ip && g_menuIndex == 2U) {
            beginPortEdit(EditMode::UdpRemotePort, state.settings.udpRemotePort);
        } else if (state.page == ScreenPage::Ip && g_menuIndex == 3U) {
            beginIpEdit(EditMode::ApIp, state.settings.apIp);
        }
        break;
    case UiEvent::Next:
        if (state.page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None) {
            g_mediaDeleteConfirmOk = !g_mediaDeleteConfirmOk;
            markUiDirty();
        } else if (state.page == ScreenPage::MediaPreview) {
            g_mediaPreview = nextMediaPreview(g_mediaPreview);
            g_mediaLoadedPreview = MediaPreviewSource::Auto;
            saveMediaPreview(g_mediaPreview);
            g_pageTransition = true;
            markUiDirty();
        } else {
            moveSelection(1);
        }
        return;
    case UiEvent::Prev:
        if (state.page == ScreenPage::Media && g_mediaDeleteTarget != MediaDeleteTarget::None) {
            g_mediaDeleteConfirmOk = !g_mediaDeleteConfirmOk;
            markUiDirty();
        } else if (state.page == ScreenPage::MediaPreview) {
            g_mediaPreview = previousMediaPreview(g_mediaPreview);
            g_mediaLoadedPreview = MediaPreviewSource::Auto;
            saveMediaPreview(g_mediaPreview);
            g_pageTransition = true;
            markUiDirty();
        } else {
            moveSelection(-1);
        }
        return;
    case UiEvent::Enter:
        switch (state.page) {
        case ScreenPage::Status:
            setPage(ScreenPage::MainMenu);
            break;
        case ScreenPage::MainMenu:
            if (g_menuIndex == 0U) {
                setPage(ScreenPage::Ip);
            } else if (g_menuIndex == 1U) {
                setPage(ScreenPage::CommHub);
            } else if (g_menuIndex == 2U) {
                setPage(ScreenPage::ToolHub);
            } else if (g_menuIndex == 3U) {
                setPage(ScreenPage::InfoOta);
            }
            break;
        case ScreenPage::CommHub:
            if (g_menuIndex == 0U) {
                setPage(ScreenPage::Wifi);
            } else if (g_menuIndex == 1U) {
                setPage(ScreenPage::Uart);
            } else if (g_menuIndex == 2U) {
                setPage(ScreenPage::Can);
            } else if (g_menuIndex == 3U) {
                const auto next = nextDataMode(state.settings.dataMode, 1);
                withAppState([&](AppState &s) {
                    s.settings.dataMode = next;
                    requestSaveAppSettings();
                });
            } else if (g_menuIndex == 4U) {
                setPage(ScreenPage::MainMenu);
            }
            break;
        case ScreenPage::ToolHub:
            if (g_menuIndex == 0U) {
                g_pinoutParent = ScreenPage::ToolHub;
                setPage(ScreenPage::Pinout);
            } else if (g_menuIndex == 1U) {
                g_mediaParent = ScreenPage::ToolHub;
                setPage(ScreenPage::Media);
            } else if (g_menuIndex == 2U) {
                setPage(ScreenPage::MainMenu);
            }
            break;
        case ScreenPage::Wifi:
            if (g_menuIndex == 0U) {
                const WifiMode mode = nextWifiMode(state.settings.wifiMode);
                withAppState([&](AppState &s) {
                    s.settings.wifiMode = mode;
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyWifi, state.settings.wifiBand, mode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == 1U) {
                const WifiBand band = (state.settings.wifiBand == WifiBand::Ghz5) ? WifiBand::Ghz2 : WifiBand::Ghz5;
                withAppState([&](AppState &s) {
                    s.settings.wifiBand = band;
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyWifi, band, state.settings.wifiMode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == 3U) {
                setPage(ScreenPage::CommHub);
            }
            break;
        case ScreenPage::Uart:
            if (g_menuIndex == 1U) {
                beginBaudEdit(state.settings.uartBaud);
            } else if (g_menuIndex == 2U) {
                const auto channel = nextUartChannel(state.settings.uartChannel, 1);
                withAppState([&](AppState &s) {
                    s.settings.uartChannel = channel;
                    requestSaveAppSettings();
                });
                markUiDirty();
            } else if (g_menuIndex == rowCount(ScreenPage::Uart) - 1U) {
                setPage(ScreenPage::CommHub);
            }
            break;
        case ScreenPage::Data:
            if (g_menuIndex == 0U) {
                const auto next = nextDataMode(state.settings.dataMode, 1);
                withAppState([&](AppState &s) {
                    s.settings.dataMode = next;
                    requestSaveAppSettings();
                });
            } else if (g_menuIndex == 1U) {
                setPage(ScreenPage::CommHub);
            }
            break;
        case ScreenPage::Ip:
            if (g_menuIndex == 0U) {
                beginIpEdit(EditMode::UdpIp, state.settings.udpRemoteIp);
            } else if (g_menuIndex == 1U) {
                beginPortEdit(EditMode::UdpLocalPort, state.settings.udpLocalPort);
            } else if (g_menuIndex == 2U) {
                beginPortEdit(EditMode::UdpRemotePort, state.settings.udpRemotePort);
            } else if (g_menuIndex == 3U) {
                beginIpEdit(EditMode::ApIp, state.settings.apIp);
            } else if (g_menuIndex == 4U) {
                setPage(ScreenPage::MainMenu);
            }
            break;
        case ScreenPage::Can:
            if (g_menuIndex == 0U) {
                withAppState([](AppState &s) {
                    s.settings.canFdEnabled = !s.settings.canFdEnabled;
                    if (!s.settings.canFdEnabled) {
                        s.settings.canBitrateSwitch = false;
                    }
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyCan, state.band, state.settings.wifiMode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == 1U) {
                withAppState([](AppState &s) {
                    s.settings.canBitrateSwitch = s.settings.canFdEnabled && !s.settings.canBitrateSwitch;
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyCan, state.band, state.settings.wifiMode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == 2U) {
                beginCanRateEdit(EditMode::CanNominal, state.settings.canNominalBitrate);
            } else if (g_menuIndex == 3U && state.settings.canFdEnabled) {
                beginCanRateEdit(EditMode::CanData, state.settings.canDataBitrate);
            } else if (g_menuIndex == 4U) {
                withAppState([](AppState &s) {
                    s.settings.canListenOnly = !s.settings.canListenOnly;
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyCan, state.band, state.settings.wifiMode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == 5U) {
                withAppState([](AppState &s) {
                    s.settings.canFilterEnabled = !s.settings.canFilterEnabled;
                    requestSaveAppSettings();
                });
                ControlAction action{ControlActionType::ApplyCan, state.band, state.settings.wifiMode, 0U};
                enqueueControlAction(action);
            } else if (g_menuIndex == rowCount(ScreenPage::Can) - 1U) {
                setPage(ScreenPage::CommHub);
            }
            break;
        case ScreenPage::Pinout:
            setPage(g_pinoutParent);
            break;
        case ScreenPage::InfoOta:
            if (g_menuIndex == 0U) {
                setPage(ScreenPage::Style);
            } else if (g_menuIndex == 1U) {
                setPage(ScreenPage::AboutInfo);
            } else if (g_menuIndex == 2U) {
                g_otaParent = ScreenPage::InfoOta;
                setPage(ScreenPage::Ota);
            } else if (g_menuIndex == 3U) {
                setPage(ScreenPage::MainMenu);
            }
            break;
        case ScreenPage::Ota:
            if (g_menuIndex == rowCount(ScreenPage::Ota) - 1U) {
                setPage(g_otaParent);
            }
            break;
        case ScreenPage::Media:
            if (g_mediaDeleteTarget != MediaDeleteTarget::None) {
                if (g_mediaDeleteConfirmOk && mediaDeleteTargetExists(g_mediaDeleteTarget)) {
                    deleteMediaTarget(g_mediaDeleteTarget);
                }
                g_mediaDeleteTarget = MediaDeleteTarget::None;
                g_mediaDeleteConfirmOk = true;
            } else if (g_menuIndex == 0U) {
                g_bootPreviewActive = false;
                g_mediaPreview = mediaSourceFromSetting(state.settings.mediaSource);
                g_mediaLoadedPreview = MediaPreviewSource::Auto;
                setPage(ScreenPage::MediaPreview);
            } else if (g_menuIndex == 1U) {
                handleMediaFileRowRotate(g_menuIndex, 1);
            } else if (g_menuIndex == 2U) {
                handleMediaFileRowRotate(g_menuIndex, 1);
            } else if (g_menuIndex == 3U) {
                withAppState([](AppState &s) {
                    s.settings.bootMediaEnabled = !s.settings.bootMediaEnabled;
                    requestSaveAppSettings();
                });
            } else if (g_menuIndex == 4U) {
                selectBootMediaFromCurrent();
            } else if (g_menuIndex == 5U) {
                setPage(g_mediaParent);
            }
            break;
        case ScreenPage::MediaPreview:
            g_mediaPreview = nextMediaPreview(g_mediaPreview);
            g_mediaLoadedPreview = MediaPreviewSource::Auto;
            saveMediaPreview(g_mediaPreview);
            g_pageTransition = true;
            break;
        case ScreenPage::AboutInfo:
            if (g_menuIndex == rowCount(ScreenPage::AboutInfo) - 1U) {
                setPage(ScreenPage::InfoOta);
            }
            break;
        case ScreenPage::Style: {
            const auto rowId = static_cast<StyleRowId>(g_menuIndex);
            if (rowId == StyleRowId::Theme) {
                g_previewOriginalTheme = state.settings.theme;
                g_previewCurrentTheme = state.settings.theme;
                g_editMode = EditMode::ThemePreview;
                markUiDirty();
            } else if (rowId == StyleRowId::Bright) {
                g_origBrightness = state.settings.brightness;
                g_editBrightness = g_origBrightness;
                g_editMode = EditMode::Brightness;
            } else if (rowId == StyleRowId::Motion) {
                g_origAnimation = state.settings.animation;
                g_editAnimation = g_origAnimation;
                g_editMode = EditMode::Animation;
            } else if (rowId == StyleRowId::Idle) {
                g_origIdleSec = state.settings.idleTimeoutSec;
                g_editIdleSec = g_origIdleSec;
                g_editMode = EditMode::IdleTimeout;
            } else if (rowId == StyleRowId::Idle) {
                g_origIdleSec = state.settings.idleTimeoutSec;
                g_editIdleSec = g_origIdleSec;
                g_editMode = EditMode::IdleTimeout;
            } else if (rowId == StyleRowId::Back) {
                setPage(ScreenPage::InfoOta);
            }
            break;
        }
        }
        break;
    }
    markUiDirty();
}

void writeLedOutputs(bool ledOn)
{
    g_statusLed.write(kLedActiveHigh ? ledOn : !ledOn);
}

bool initDisplayUi()
{
    static_cast<void>(g_lvglTheme.initDark());
    applyDisplayBrightness(0U);
    g_displayFirstFramePending = true;

    g_screen = lv_obj_create(nullptr);
    lv_obj_clear_flag(g_screen, LV_OBJ_FLAG_SCROLLABLE);
    styleScreen();
    lv_screen_load(g_screen);

    g_panel = lv_obj_create(g_screen);
    lv_obj_remove_style_all(g_panel);
    lv_obj_clear_flag(g_panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_panel, kPanelX, kPanelY);
    lv_obj_set_size(g_panel, kPanelW, kPanelH);
    lv_obj_set_style_bg_color(g_panel, lv_color_hex(0x0B111C), 0);
    lv_obj_set_style_bg_opa(g_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_panel, 0, 0);
    lv_obj_set_style_border_color(g_panel, lv_color_hex(0x05080C), 0);
    lv_obj_set_style_radius(g_panel, 0, 0);
    lv_obj_set_style_pad_all(g_panel, 0, 0);
    lv_obj_move_foreground(g_panel);

    g_titleAccentBar = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_titleAccentBar);
    lv_obj_clear_flag(g_titleAccentBar, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_titleAccentBar, 4, 4);
    lv_obj_set_size(g_titleAccentBar, 3, 12);
    lv_obj_set_style_bg_color(g_titleAccentBar, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_bg_opa(g_titleAccentBar, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_titleAccentBar, 2, 0);
    lv_obj_set_style_border_width(g_titleAccentBar, 0, 0);
    lv_obj_add_flag(g_titleAccentBar, LV_OBJ_FLAG_HIDDEN);

    g_title = lv_label_create(g_panel);
    lv_obj_remove_style_all(g_title);
    lv_obj_set_pos(g_title, 6, 2);
    lv_obj_set_size(g_title, 82, 18);
    lv_obj_set_style_text_font(g_title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_title, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_align(g_title, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(g_title, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_title, "ROTOR");

    g_pageBadge = lv_label_create(g_panel);
    lv_obj_remove_style_all(g_pageBadge);
    lv_obj_set_pos(g_pageBadge, 93, 3);
    lv_obj_set_size(g_pageBadge, 29, 13);
    lv_obj_set_style_text_font(g_pageBadge, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(g_pageBadge, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_text_align(g_pageBadge, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_pad_top(g_pageBadge, 1, 0);
    lv_obj_set_style_bg_color(g_pageBadge, lv_color_hex(0x102A47), 0);
    lv_obj_set_style_bg_opa(g_pageBadge, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_pageBadge, 0, 0);
    lv_obj_set_style_radius(g_pageBadge, 5, 0);
    lv_label_set_text(g_pageBadge, "1/4");

    auto makeNetIndicator = [](int x, const char *text) -> lv_obj_t * {
        lv_obj_t *obj = lv_label_create(g_panel);
        lv_obj_remove_style_all(obj);
        lv_obj_set_pos(obj, x, 2);
        lv_obj_set_size(obj, 22, 14);
        lv_obj_set_style_text_font(obj, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_align(obj, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_pad_left(obj, 0, 0);
        lv_obj_set_style_pad_right(obj, 0, 0);
        lv_obj_set_style_pad_top(obj, 1, 0);
        lv_obj_set_style_pad_bottom(obj, 0, 0);
        lv_obj_set_style_radius(obj, 3, 0);
        lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(0x142033), 0);
        lv_obj_set_style_text_color(obj, lv_color_hex(0x64748B), 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(0x0E3A2F), LV_STATE_CHECKED);
        lv_obj_set_style_text_color(obj, lv_color_hex(0x34D399), LV_STATE_CHECKED);
        lv_label_set_long_mode(obj, LV_LABEL_LONG_CLIP);
        lv_label_set_text(obj, text);
        lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
        return obj;
    };
    g_apIndicator = makeNetIndicator(52, "AP");
    g_staIndicator = makeNetIndicator(75, "STA");

    g_titleLine = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_titleLine);
    lv_obj_clear_flag(g_titleLine, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_titleLine, 5, kAccentLineY);
    lv_obj_set_size(g_titleLine, 117, 1);
    lv_obj_set_style_bg_color(g_titleLine, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_bg_opa(g_titleLine, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_titleLine, 0, 0);

    g_focusPill = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_focusPill);
    lv_obj_clear_flag(g_focusPill, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(g_focusPill, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g_focusPill, 2, 0);
    lv_obj_set_style_border_color(g_focusPill, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_opa(g_focusPill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_focusPill, 6, 0);
    lv_obj_add_flag(g_focusPill, LV_OBJ_FLAG_HIDDEN);

    g_splitLine = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_splitLine);
    lv_obj_clear_flag(g_splitLine, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_splitLine, 62, 26);
    lv_obj_set_size(g_splitLine, 1, 89);
    lv_obj_set_style_bg_color(g_splitLine, lv_color_hex(0xB8B7B0), 0);
    lv_obj_set_style_bg_opa(g_splitLine, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_splitLine, 0, 0);
    lv_obj_add_flag(g_splitLine, LV_OBJ_FLAG_HIDDEN);

    g_scrollTrack = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_scrollTrack);
    lv_obj_clear_flag(g_scrollTrack, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_scrollTrack, kScrollTrackX, kScrollTrackY);
    lv_obj_set_size(g_scrollTrack, 2, kScrollTrackH);
    lv_obj_set_style_bg_color(g_scrollTrack, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_bg_opa(g_scrollTrack, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_scrollTrack, 1, 0);
    lv_obj_set_style_border_width(g_scrollTrack, 0, 0);
    lv_obj_add_flag(g_scrollTrack, LV_OBJ_FLAG_HIDDEN);

    g_scrollThumb = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_scrollThumb);
    lv_obj_clear_flag(g_scrollThumb, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_scrollThumb, kScrollTrackX, kScrollTrackY);
    lv_obj_set_size(g_scrollThumb, 2, 16);
    lv_obj_set_style_bg_color(g_scrollThumb, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_bg_opa(g_scrollThumb, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_scrollThumb, 2, 0);
    lv_obj_set_style_border_width(g_scrollThumb, 0, 0);
    lv_obj_add_flag(g_scrollThumb, LV_OBJ_FLAG_HIDDEN);

    auto makePeek = [](int x) -> std::pair<lv_obj_t *, lv_obj_t *> {
        auto *card = lv_obj_create(g_panel);
        lv_obj_remove_style_all(card);
        lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_pos(card, x, 34);
        lv_obj_set_size(card, 18, 60);
        lv_obj_set_style_bg_color(card, lv_color_hex(0x0E1726), 0);
        lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(card, 1, 0);
        lv_obj_set_style_border_color(card, lv_color_hex(0x334155), 0);
        lv_obj_set_style_radius(card, 10, 0);
        lv_obj_add_flag(card, LV_OBJ_FLAG_HIDDEN);
        auto *ico = lv_label_create(card);
        lv_obj_remove_style_all(ico);
        lv_obj_set_pos(ico, 0, 21);
        lv_obj_set_size(ico, 16, 18);
        lv_obj_set_style_text_font(ico, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(ico, lv_color_hex(0x64748B), 0);
        lv_obj_set_style_text_align(ico, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(ico, "");
        return {card, ico};
    };
    auto leftPeek = makePeek(-4);
    g_wheelLeftPeek = leftPeek.first;
    g_wheelLeftIcon = leftPeek.second;
    auto rightPeek = makePeek(114);
    g_wheelRightPeek = rightPeek.first;
    g_wheelRightIcon = rightPeek.second;

    g_wheelCenterCard = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_wheelCenterCard);
    lv_obj_clear_flag(g_wheelCenterCard, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_wheelCenterCard, 18, 24);
    lv_obj_set_size(g_wheelCenterCard, 92, 82);
    lv_obj_set_style_bg_color(g_wheelCenterCard, lv_color_hex(0x162A45), 0);
    lv_obj_set_style_bg_opa(g_wheelCenterCard, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_wheelCenterCard, 2, 0);
    lv_obj_set_style_border_color(g_wheelCenterCard, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_opa(g_wheelCenterCard, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_wheelCenterCard, 14, 0);
    lv_obj_add_flag(g_wheelCenterCard, LV_OBJ_FLAG_HIDDEN);

    g_wheelIcon = lv_label_create(g_wheelCenterCard);
    lv_obj_remove_style_all(g_wheelIcon);
    lv_obj_set_pos(g_wheelIcon, 0, 7);
    lv_obj_set_size(g_wheelIcon, 88, 30);
    lv_obj_set_style_text_font(g_wheelIcon, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(g_wheelIcon, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_text_align(g_wheelIcon, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(g_wheelIcon, "");

    g_wheelOrbitRing = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_wheelOrbitRing);
    lv_obj_clear_flag(g_wheelOrbitRing, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_wheelOrbitRing, 22, 17);
    lv_obj_set_size(g_wheelOrbitRing, 84, 84);
    lv_obj_set_style_radius(g_wheelOrbitRing, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(g_wheelOrbitRing, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g_wheelOrbitRing, 1, 0);
    lv_obj_set_style_border_color(g_wheelOrbitRing, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_opa(g_wheelOrbitRing, LV_OPA_70, 0);
    lv_obj_add_flag(g_wheelOrbitRing, LV_OBJ_FLAG_HIDDEN);

    for (std::size_t i = 0; i < g_wheelNodes.size(); ++i) {
        auto *node = lv_obj_create(g_panel);
        lv_obj_remove_style_all(node);
        lv_obj_clear_flag(node, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(node, lv_color_hex(0x0E1726), 0);
        lv_obj_set_style_bg_opa(node, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(node, 2, 0);
        lv_obj_set_style_border_color(node, lv_color_hex(0x334155), 0);
        lv_obj_set_style_border_opa(node, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(node, LV_RADIUS_CIRCLE, 0);
        lv_obj_add_flag(node, LV_OBJ_FLAG_HIDDEN);
        g_wheelNodes[i] = node;

        auto *ico = lv_label_create(node);
        lv_obj_remove_style_all(ico);
        lv_obj_set_style_text_font(ico, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(ico, lv_color_hex(0x64748B), 0);
        lv_obj_set_style_text_align(ico, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(ico, wheelIcon(static_cast<std::uint8_t>(i)));
        lv_obj_center(ico);
        g_wheelNodeIcons[i] = ico;
    }

    g_wheelTitle = lv_label_create(g_panel);
    lv_obj_remove_style_all(g_wheelTitle);
    lv_obj_set_pos(g_wheelTitle, 12, 74);
    lv_obj_set_size(g_wheelTitle, 104, 15);
    lv_obj_set_style_text_font(g_wheelTitle, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_wheelTitle, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_align(g_wheelTitle, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(g_wheelTitle, "");
    lv_obj_add_flag(g_wheelTitle, LV_OBJ_FLAG_HIDDEN);

    g_wheelSubtitle = lv_label_create(g_panel);
    lv_obj_remove_style_all(g_wheelSubtitle);
    lv_obj_set_pos(g_wheelSubtitle, 6, 92);
    lv_obj_set_size(g_wheelSubtitle, 116, 13);
    lv_obj_set_style_text_font(g_wheelSubtitle, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(g_wheelSubtitle, lv_color_hex(0xCBD5E1), 0);
    lv_obj_set_style_text_align(g_wheelSubtitle, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_wheelSubtitle, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_wheelSubtitle, "");
    lv_obj_add_flag(g_wheelSubtitle, LV_OBJ_FLAG_HIDDEN);

    for (auto &dot : g_wheelDots) {
        dot = lv_obj_create(g_panel);
        lv_obj_remove_style_all(dot);
        lv_obj_clear_flag(dot, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(dot, 3, 0);
        lv_obj_add_flag(dot, LV_OBJ_FLAG_HIDDEN);
    }

    auto makeDashLabel = [](int x, int y, int w, int h, const lv_font_t *font, lv_text_align_t align) -> lv_obj_t * {
        lv_obj_t *lbl = lv_label_create(g_panel);
        lv_obj_remove_style_all(lbl);
        lv_obj_set_pos(lbl, x, y);
        lv_obj_set_size(lbl, w, h);
        lv_obj_set_style_text_font(lbl, font, 0);
        lv_obj_set_style_text_align(lbl, align, 0);
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_CLIP);
        lv_label_set_text(lbl, "");
        lv_obj_add_flag(lbl, LV_OBJ_FLAG_HIDDEN);
        return lbl;
    };
    g_dashWifiIcon = makeDashLabel(6, 6, 16, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_LEFT);
    g_dashNetMode = makeDashLabel(24, 6, 54, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_LEFT);
    g_dashNetBand = makeDashLabel(78, 6, 44, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_RIGHT);
    g_dashIpLabel = makeDashLabel(4, 28, 120, 20, &lv_font_montserrat_14, LV_TEXT_ALIGN_CENTER);
    for (int i = 0; i < 3; ++i) {
        const int ry = 58 + i * 22;
        g_dashRowIcons[i] = makeDashLabel(8, ry, 16, 15, &lv_font_montserrat_12, LV_TEXT_ALIGN_LEFT);
        g_dashRowTitles[i] = makeDashLabel(26, ry, 42, 15, &lv_font_montserrat_12, LV_TEXT_ALIGN_LEFT);
        g_dashRowValues[i] = makeDashLabel(70, ry, 52, 15, &lv_font_montserrat_12, LV_TEXT_ALIGN_RIGHT);
    }
    g_dashNavPill = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_dashNavPill);
    lv_obj_clear_flag(g_dashNavPill, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_dashNavPill, 6, 105);
    lv_obj_set_size(g_dashNavPill, 116, 20);
    lv_obj_set_style_bg_opa(g_dashNavPill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_dashNavPill, 6, 0);
    lv_obj_add_flag(g_dashNavPill, LV_OBJ_FLAG_HIDDEN);
    g_dashNavLeft = lv_label_create(g_dashNavPill);
    lv_obj_remove_style_all(g_dashNavLeft);
    lv_obj_set_pos(g_dashNavLeft, 6, 3);
    lv_obj_set_size(g_dashNavLeft, 14, 14);
    lv_obj_set_style_text_font(g_dashNavLeft, &lv_font_montserrat_12, 0);
    lv_label_set_text(g_dashNavLeft, LV_SYMBOL_LEFT);
    g_dashNavTitle = lv_label_create(g_dashNavPill);
    lv_obj_remove_style_all(g_dashNavTitle);
    lv_obj_set_pos(g_dashNavTitle, 22, 3);
    lv_obj_set_size(g_dashNavTitle, 72, 14);
    lv_obj_set_style_text_font(g_dashNavTitle, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(g_dashNavTitle, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(g_dashNavTitle, "Live");
    g_dashNavRight = lv_label_create(g_dashNavPill);
    lv_obj_remove_style_all(g_dashNavRight);
    lv_obj_set_pos(g_dashNavRight, 98, 3);
    lv_obj_set_size(g_dashNavRight, 14, 14);
    lv_obj_set_style_text_font(g_dashNavRight, &lv_font_montserrat_12, 0);
    lv_label_set_text(g_dashNavRight, LV_SYMBOL_RIGHT);

    for (std::size_t i = 0; i < g_digitBoxes.size(); ++i) {
        g_digitBoxes[i] = lv_obj_create(g_panel);
        lv_obj_remove_style_all(g_digitBoxes[i]);
        lv_obj_clear_flag(g_digitBoxes[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_opa(g_digitBoxes[i], LV_OPA_TRANSP, 0);
        lv_obj_add_flag(g_digitBoxes[i], LV_OBJ_FLAG_HIDDEN);
        g_digitLabels[i] = lv_label_create(g_digitBoxes[i]);
        lv_obj_remove_style_all(g_digitLabels[i]);
        lv_obj_set_pos(g_digitLabels[i], 0, 2);
        lv_obj_set_style_text_font(g_digitLabels[i], &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_align(g_digitLabels[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(g_digitLabels[i], "");
    }
    g_digitUpArrow = makeDashLabel(0, 30, 14, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(g_digitUpArrow, LV_SYMBOL_UP);
    g_digitDownArrow = makeDashLabel(0, 72, 14, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(g_digitDownArrow, LV_SYMBOL_DOWN);
    g_digitUnitLabel = makeDashLabel(24, 86, 80, 14, &lv_font_montserrat_12, LV_TEXT_ALIGN_CENTER);
    g_digitHintBar = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_digitHintBar);
    lv_obj_clear_flag(g_digitHintBar, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_digitHintBar, 6, 105);
    lv_obj_set_size(g_digitHintBar, 116, 20);
    lv_obj_set_style_bg_opa(g_digitHintBar, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_digitHintBar, 6, 0);
    lv_obj_add_flag(g_digitHintBar, LV_OBJ_FLAG_HIDDEN);
    g_digitHintLeft = lv_label_create(g_digitHintBar);
    lv_obj_remove_style_all(g_digitHintLeft);
    lv_obj_set_pos(g_digitHintLeft, 8, 3);
    lv_obj_set_size(g_digitHintLeft, 44, 14);
    lv_obj_set_style_text_font(g_digitHintLeft, &lv_font_montserrat_12, 0);
    lv_label_set_text(g_digitHintLeft, "Back");
    g_digitHintRight = lv_label_create(g_digitHintBar);
    lv_obj_remove_style_all(g_digitHintRight);
    lv_obj_set_pos(g_digitHintRight, 58, 3);
    lv_obj_set_size(g_digitHintRight, 52, 14);
    lv_obj_set_style_text_font(g_digitHintRight, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(g_digitHintRight, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_text(g_digitHintRight, LV_SYMBOL_OK " Apply");

    g_brightBarTrack = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_brightBarTrack);
    lv_obj_clear_flag(g_brightBarTrack, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(g_brightBarTrack, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_brightBarTrack, 2, 0);
    lv_obj_add_flag(g_brightBarTrack, LV_OBJ_FLAG_HIDDEN);
    g_brightBarFill = lv_obj_create(g_brightBarTrack);
    lv_obj_remove_style_all(g_brightBarFill);
    lv_obj_clear_flag(g_brightBarFill, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_brightBarFill, 0, 0);
    lv_obj_set_style_bg_opa(g_brightBarFill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_brightBarFill, 2, 0);

    g_themePreviewCard = lv_obj_create(g_panel);
    lv_obj_remove_style_all(g_themePreviewCard);
    lv_obj_clear_flag(g_themePreviewCard, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_themePreviewCard, 5, 24);
    lv_obj_set_size(g_themePreviewCard, 118, 98);
    lv_obj_set_style_bg_opa(g_themePreviewCard, LV_OPA_COVER, 0);
    lv_obj_add_flag(g_themePreviewCard, LV_OBJ_FLAG_HIDDEN);
    g_themePreviewName = lv_label_create(g_themePreviewCard);
    lv_obj_remove_style_all(g_themePreviewName);
    lv_obj_set_pos(g_themePreviewName, 4, 4);
    lv_obj_set_size(g_themePreviewName, 76, 18);
    lv_obj_set_style_text_font(g_themePreviewName, &lv_font_montserrat_14, 0);
    lv_label_set_text(g_themePreviewName, "Sky");
    g_themePreviewIdx = lv_label_create(g_themePreviewCard);
    lv_obj_remove_style_all(g_themePreviewIdx);
    lv_obj_set_pos(g_themePreviewIdx, 82, 6);
    lv_obj_set_size(g_themePreviewIdx, 32, 14);
    lv_obj_set_style_text_font(g_themePreviewIdx, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(g_themePreviewIdx, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_text(g_themePreviewIdx, "1/7");
    g_themePreviewSample = lv_obj_create(g_themePreviewCard);
    lv_obj_remove_style_all(g_themePreviewSample);
    lv_obj_clear_flag(g_themePreviewSample, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(g_themePreviewSample, 2, 30);
    lv_obj_set_size(g_themePreviewSample, 114, 26);
    lv_obj_set_style_bg_opa(g_themePreviewSample, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(g_themePreviewSample, 7, 0);
    g_themePreviewSampleTitle = lv_label_create(g_themePreviewSample);
    lv_obj_remove_style_all(g_themePreviewSampleTitle);
    lv_obj_set_pos(g_themePreviewSampleTitle, 8, 6);
    lv_obj_set_size(g_themePreviewSampleTitle, 46, 14);
    lv_obj_set_style_text_font(g_themePreviewSampleTitle, &lv_font_montserrat_12, 0);
    lv_label_set_text(g_themePreviewSampleTitle, "UART");
    g_themePreviewSampleVal = lv_label_create(g_themePreviewSample);
    lv_obj_remove_style_all(g_themePreviewSampleVal);
    lv_obj_set_pos(g_themePreviewSampleVal, 56, 6);
    lv_obj_set_size(g_themePreviewSampleVal, 50, 14);
    lv_obj_set_style_text_font(g_themePreviewSampleVal, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(g_themePreviewSampleVal, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_text(g_themePreviewSampleVal, "153600");
    g_themePreviewHint = lv_label_create(g_themePreviewCard);
    lv_obj_remove_style_all(g_themePreviewHint);
    lv_obj_set_pos(g_themePreviewHint, 2, 74);
    lv_obj_set_size(g_themePreviewHint, 114, 14);
    lv_obj_set_style_text_font(g_themePreviewHint, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_align(g_themePreviewHint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(g_themePreviewHint, "Press:Save  Hold:Back");

    if (g_startupUiHidden) {
        lv_obj_set_style_bg_color(g_screen, lv_color_hex(0x000000), 0);
        setObjHiddenIfChanged(g_panel, true);
        lv_refr_now(nullptr);
    }

    if (!g_startupUiHidden) {
        rebuildUi();
    }
    ESP_LOGI(kTag, "display ui init ok");
    return true;
}

} // namespace

bool initDisplay()
{
    if (g_uiEvents == nullptr) {
        g_uiEvents = xQueueCreate(32, sizeof(UiEvent));
    }
    if (g_controlQueue == nullptr) {
        g_controlQueue = xQueueCreate(4, sizeof(ControlAction));
    }
    ESP_LOGI(kTag, "display init begin: st7735 lvgl width=%d height=%d", kDisplayWidth, kDisplayHeight);
    // ST7735 writes are synchronous. One large partial buffer permits a complete
    // redraw in one traversal while preserving small dirty rectangles on input.
    lv_init();
    const auto status = g_lvglDisplay.init();
    if (status != Status::Ok) {
        ESP_LOGE(kTag, "lvgl/st7735 init failed status=%d", static_cast<int>(status));
        return false;
    }
    constexpr std::size_t bytes = kDisplayWidth * kDisplayBufferRows * sizeof(std::uint16_t);
    g_dmaFlushBuf = static_cast<std::uint8_t *>(heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (g_dmaFlushBuf == nullptr) {
        g_dmaFlushBuf = static_cast<std::uint8_t *>(heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (g_dmaFlushBuf == nullptr) {
        ESP_LOGE(kTag, "display draw buffer unavailable");
        return false;
    }
    auto *display = lv_display_create(kDisplayWidth, kDisplayHeight);
    if (display == nullptr) {
        heap_caps_free(g_dmaFlushBuf);
        g_dmaFlushBuf = nullptr;
        return false;
    }
    g_lvglDisplay.bind(display);
    slide.current = static_cast<std::uint8_t *>(heap_caps_malloc(kPageBytes * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (slide.current) {
        slide.previous = slide.current + kPageBytes;
        slide.output = slide.previous + kPageBytes;
        slide.published = slide.output + kPageBytes;
    }
    lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(display, g_dmaFlushBuf, nullptr, bytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_default(display);
    lv_timer_set_period(lv_display_get_refr_timer(display), 15U);
    lv_display_set_flush_cb(display, [](lv_display_t *d, const lv_area_t *area, std::uint8_t *pixels) {
        const auto width = lv_area_get_width(area);
        const auto height = lv_area_get_height(area);
        const bool last = lv_display_flush_is_last(d);
        const auto start = esp_timer_get_time();
        lv_draw_sw_rgb565_swap(pixels,static_cast<std::uint32_t>(width * height));
        if (slide.current) {
            auto *dst = slide.current + area->y1 * kLineBytes + area->x1 * 2;
            if (width == kDisplayWidth) {
                std::memcpy(dst, pixels, height * kLineBytes);
            } else {
                for (int y = 0; y < height; ++y) {
                    std::memcpy(dst + y * kLineBytes, pixels + y * width * 2, width * 2);
                }
            }
            if (last) {
                slide.valid = true;
            }
            if (slide.pending || slide.frame) {
                if (last && slide.pending) {
                    slide.pending = false;
                    slide.frame = 1;
                }
                lv_display_flush_ready(d);
                return;
            }
        }
        const auto status = g_lvglDisplay.flush(area->x1, area->y1, width, height,
            ByteView(pixels, static_cast<std::size_t>(width * height * 2)));
        g_busTimeUs += esp_timer_get_time() - start;
        ++g_flushBlocks;
        if (status != Status::Ok) { ++g_flushErrors; g_failedFrame = true; }
        g_lastFlushX = area->x1;
        g_lastFlushY = area->y1;
        g_lastFlushW = width;
        g_lastFlushH = height;
        if (last) {
            if (!g_failedFrame) {
                ++g_completedFrames;
                g_totalCompletedFrames.fetch_add(1, std::memory_order_relaxed);
                if (slide.published != nullptr && slide.current != nullptr) {
                    taskENTER_CRITICAL(&g_diagMux);
                    std::memcpy(slide.published, slide.current, kPageBytes);
                    taskEXIT_CRITICAL(&g_diagMux);
                }
            }
            g_failedFrame = false;
        }
        lv_display_flush_ready(d);
    });
    ESP_LOGI(kTag, "display port init ok");
    return true;
}

void requestUiRefresh()
{
    markUiDirty();
}

void requestBootMediaPlayback()
{
    g_bootMediaPlaybackPending = true;
}

void markBootNetworkReady()
{
    g_bootNetworkReady.store(true, std::memory_order_release);
}

bool isBootNetworkReady()
{
    return g_bootNetworkReady.load(std::memory_order_acquire);
}

void publishDiagSnapshot()
{
    UiDiagSnapshot snap{};
    snap.totalFrames = g_totalCompletedFrames.load(std::memory_order_relaxed);
    snap.queuePeak = g_queuePeak.load(std::memory_order_relaxed);
    snap.queueDrops = g_queueDrops.load(std::memory_order_relaxed);
    snap.queueCoalesced = g_queueCoalesced.load(std::memory_order_relaxed);
    snap.editMode = static_cast<std::uint8_t>(g_editMode);
    snap.windowStart = windowStartIndex(copyAppState().page);
    snap.menuIndex = g_menuIndex;
    snap.brightnessChanges = g_brightnessChanges.load(std::memory_order_relaxed);
    snap.lastFlushX = g_lastFlushX;
    snap.lastFlushY = g_lastFlushY;
    snap.lastFlushW = g_lastFlushW;
    snap.lastFlushH = g_lastFlushH;
    if (g_focusPill != nullptr && !lv_obj_has_flag(g_focusPill, LV_OBJ_FLAG_HIDDEN)) {
        snap.focusX = lv_obj_get_x(g_focusPill);
        snap.focusY = lv_obj_get_y(g_focusPill);
        snap.focusW = lv_obj_get_width(g_focusPill);
        snap.focusH = lv_obj_get_height(g_focusPill);
    }
    taskENTER_CRITICAL(&g_diagMux);
    g_publishedDiag = snap;
    taskEXIT_CRITICAL(&g_diagMux);
}

UiDiagSnapshot uiDiagSnapshot()
{
    taskENTER_CRITICAL(&g_diagMux);
    const UiDiagSnapshot snap = g_publishedDiag;
    taskEXIT_CRITICAL(&g_diagMux);
    return snap;
}

bool copyScreenFramebuffer(std::uint8_t *dst, std::size_t size)
{
    if (dst == nullptr || size < kPageBytes || slide.published == nullptr) {
        return false;
    }
    taskENTER_CRITICAL(&g_diagMux);
    std::memcpy(dst, slide.published, kPageBytes);
    taskEXIT_CRITICAL(&g_diagMux);
    return true;
}

#ifdef C5_DIAGNOSTICS
void startDisplayTest() { g_testDisplay.store(true); }
void testPageSlide(bool back) { pushEvent(back ? UiEvent::Back : UiEvent::SystemMenu); }
void startMenuWalkthroughTest() { g_testMenu.store(true); }
void injectUiEvent(int code)
{
    switch (code) {
    case 0: pushEvent(UiEvent::Next); break;
    case 1: pushEvent(UiEvent::Prev); break;
    case 2: pushEvent(UiEvent::Enter); break;
    case 3: pushEvent(UiEvent::Back); break;
    case 4: pushEvent(UiEvent::SystemMenu); break;
    case 5: pushEvent(UiEvent::Field); break;
    case 6: pushEvent(UiEvent::Pinout); break;
    default: break;
    }
}
#endif

void displayTask(void *)
{
    if (!g_uiInitialized) {
        ESP_LOGI(kTag, "display ui task init task=%s", pcTaskGetName(nullptr));
        g_uiInitialized = initDisplayUi();
        if (!g_uiInitialized) {
            ESP_LOGE(kTag, "display ui init failed");
            vTaskDelete(nullptr);
            return;
        }
    }
    g_statusSignature = statusSignature(copyAppState());
    int64_t lastLiveStatusRefreshUs = 0;
    std::uint32_t perfFrames = 0U;
    std::uint32_t perfRebuilds = 0U;
    std::uint32_t perfSelectionRefreshes = 0U;
    std::uint32_t perfHandlerLastUs = 0U;
    std::uint32_t perfHandlerMaxUs = 0U;
    std::uint32_t perfSlowFrames = 0U;
    std::uint32_t perfTickLastMs = 0U;
    std::uint32_t perfTickClampFrames = 0U;
    std::uint32_t perfLateFrames = 0U;
    std::uint32_t perfLateMaxMs = 0U;
    std::uint64_t perfHandlerTotalUs = 0U;
    int64_t perfLastReportUs = esp_timer_get_time();
    int64_t previousFrameStartUs = perfLastReportUs;
    int64_t lastLvglTickUs = perfLastReportUs;
    TickType_t frameWakeTick = xTaskGetTickCount();
    std::uint32_t frameFraction = 0;
#ifdef C5_DIAGNOSTICS
    int64_t testStart = 0;
    lv_obj_t *marker = nullptr;
    std::uint32_t testFrames = 0;
    std::uint32_t testErrors = 0;
    std::uint32_t fullFrames = 0;
    int64_t fullElapsedUs = 0;

    static constexpr UiEvent kMenuSteps[] = {
        UiEvent::Next, UiEvent::Next, UiEvent::Prev, UiEvent::Prev,
        UiEvent::Enter, // CommHub
        UiEvent::Next, UiEvent::Enter, // Uart
        UiEvent::Next, UiEvent::Back,  // back to CommHub
        UiEvent::Next, UiEvent::Enter, // Can
        UiEvent::Next, UiEvent::Back,  // back to CommHub
        UiEvent::Back,                 // back to Status
        UiEvent::Next, UiEvent::Enter, // ToolHub
        UiEvent::Next, UiEvent::Enter, // Style
        UiEvent::Back, UiEvent::Back,  // back to Status
    };
    bool menuTestActive = false;
    std::size_t menuStepIdx = 0;
    int64_t menuNextStepUs = 0;
    std::uint32_t menuStartFrames = 0;
    std::uint32_t menuStartErrors = 0;
    std::uint32_t menuStartBrightness = 0;
    std::uint32_t menuStepSamples[32]{};
    std::size_t menuSampleCount = 0;
    int64_t menuStepTriggerUs = 0;
    bool menuAwaitingFrame = false;
#endif
    const int64_t displayStartUs = esp_timer_get_time();
    bool bootStorageReady = false;
    while (true) {
        const int64_t frameStartUs = esp_timer_get_time();
        const int64_t frameIntervalUs = frameStartUs - previousFrameStartUs;
        previousFrameStartUs = frameStartUs;
        constexpr std::uint32_t kUiLateThresholdUs = (kUiFramePeriodMs + kUiFrameLateSlackMs) * 1000U;
        if (frameIntervalUs > static_cast<int64_t>(kUiLateThresholdUs)) {
            const auto lateMs = static_cast<std::uint32_t>(
                (frameIntervalUs - static_cast<int64_t>(kUiFramePeriodMs * 1000U) + 999LL) / 1000LL);
            perfLateFrames += 1U;
            perfLateMaxMs = std::max(perfLateMaxMs, lateMs);
        }
        UiEvent event{};
        int pendingSteps = 0;
        auto flushSteps = [&]() {
            if (pendingSteps != 0) {
                const UiEvent stepEv = (pendingSteps > 0) ? UiEvent::Next : UiEvent::Prev;
                const int count = std::abs(pendingSteps);
                if (count > 1) {
                    g_queueCoalesced.fetch_add(static_cast<std::uint32_t>(count - 1), std::memory_order_relaxed);
                }
                for (int i = 0; i < count; ++i) {
                    handleEvent(stepEv);
                }
                pendingSteps = 0;
            }
        };
        while (popEvent(event)) {
            if (slide.frame > 0U) {
                slide.frame = 0U;
                slide.pending = false;
                lv_obj_invalidate(g_screen);
            }
            if (event == UiEvent::Next) {
                if (pendingSteps < 0) flushSteps();
                pendingSteps++;
            } else if (event == UiEvent::Prev) {
                if (pendingSteps > 0) flushSteps();
                pendingSteps--;
            } else {
                flushSteps();
                handleEvent(event);
            }
        }
        flushSteps();
#ifdef C5_DIAGNOSTICS
        if (g_testMenu.exchange(false) && !menuTestActive) {
            menuTestActive = true;
            menuStepIdx = 0;
            menuNextStepUs = frameStartUs;
            menuStartFrames = static_cast<std::uint32_t>(g_totalCompletedFrames.load(std::memory_order_relaxed));
            menuStartErrors = g_flushErrors;
            menuStartBrightness = g_brightnessChanges.load(std::memory_order_relaxed);
            menuSampleCount = 0;
            menuAwaitingFrame = false;
        }
        if (menuTestActive && frameStartUs >= menuNextStepUs) {
            if (menuStepIdx < std::size(kMenuSteps)) {
                menuStepTriggerUs = esp_timer_get_time();
                menuAwaitingFrame = true;
                handleEvent(kMenuSteps[menuStepIdx++]);
                menuNextStepUs = frameStartUs + 85000;
            } else {
                std::uint64_t sum = 0;
                std::uint32_t maxUs = 0;
                for (std::size_t i = 0; i < menuSampleCount; ++i) {
                    sum += menuStepSamples[i];
                    if (menuStepSamples[i] > maxUs) maxUs = menuStepSamples[i];
                }
                std::sort(menuStepSamples, menuStepSamples + menuSampleCount);
                const std::uint32_t avgUs = menuSampleCount ? static_cast<std::uint32_t>(sum / menuSampleCount) : 0U;
                const std::uint32_t p95Us = menuSampleCount ? menuStepSamples[(menuSampleCount * 95U) / 100U] : 0U;
                const std::uint32_t totalDelta = static_cast<std::uint32_t>(
                    g_totalCompletedFrames.load(std::memory_order_relaxed) - menuStartFrames);
                ESP_LOGI(kTag,
                         "MENU_RESULT steps=%u frames=%lu flush_errors=%lu avg_us=%lu p95_us=%lu max_us=%lu brightness_changes=%lu",
                         static_cast<unsigned>(std::size(kMenuSteps)),
                         static_cast<unsigned long>(totalDelta),
                         static_cast<unsigned long>(g_flushErrors - menuStartErrors),
                         static_cast<unsigned long>(avgUs),
                         static_cast<unsigned long>(p95Us),
                         static_cast<unsigned long>(maxUs),
                         static_cast<unsigned long>(g_brightnessChanges.load(std::memory_order_relaxed) - menuStartBrightness));
                menuTestActive = false;
            }
        }
#endif
        if (frameStartUs - lastLiveStatusRefreshUs >= kLiveStatusRefreshMinUs) {
            lastLiveStatusRefreshUs = frameStartUs;
            const AppState currentState = copyAppState();
            if ((g_editMode != EditMode::ThemePreview && currentState.settings.theme != g_activeTheme) ||
                currentState.settings.lightTheme != g_activeLightTheme) {
                markUiDirty();
            }
            const std::uint32_t currentSignature = statusSignature(currentState);
            if (currentSignature != g_statusSignature) {
                g_statusSignature = currentSignature;
                if (g_lastRenderedPage == currentState.page && currentState.page != ScreenPage::MediaPreview) {
                    markSelectionDirty();
                } else {
                    markUiDirty();
                }
            }
        }
        if (!g_startupUiHidden && g_uiDirty.exchange(false)) {
            rebuildUi();
            perfRebuilds += 1U;
        } else if (!g_startupUiHidden && g_selectionOnlyDirty) {
            refreshSelectionOnly();
            perfSelectionRefreshes += 1U;
        }
        updateBuiltinMediaAnimation();
#ifdef C5_DIAGNOSTICS
        if (g_testDisplay.exchange(false) && !marker) {
            marker = lv_obj_create(lv_layer_top());
            lv_obj_remove_style_all(marker);
            lv_obj_set_size(marker, 24, 3);
            lv_obj_set_style_bg_color(marker, lv_color_hex(0x0098D8), 0);
            lv_obj_set_style_bg_opa(marker, LV_OPA_COVER, 0);
            testStart = frameStartUs;
            testFrames = 0;
            testErrors = g_flushErrors;
            fullElapsedUs = 0;
        }
        if (marker) {
            const int64_t elapsed = frameStartUs - testStart;
            if (fullElapsedUs == 0 && elapsed >= 8000000) {
                fullFrames = testFrames;
                fullElapsedUs = elapsed;
                testFrames = 0;
            }
            if (fullElapsedUs != 0 && elapsed - fullElapsedUs >= 4000000) {
                ESP_LOGI(kTag, "PANEL_RESULT frames=%lu us=%lld errors=%lu partial_frames=%lu partial_us=%lld",
                         (unsigned long)fullFrames, (long long)fullElapsedUs, (unsigned long)(g_flushErrors-testErrors),
                         (unsigned long)testFrames, (long long)(elapsed - fullElapsedUs));
                lv_obj_delete(marker);
                marker = nullptr;
            } else {
                lv_obj_set_pos(marker, (elapsed / 10000) % 104, 125);
                if (fullElapsedUs == 0) lv_obj_invalidate(g_screen);
            }
        }
        const auto completedBefore = g_completedFrames;
#endif
        bool tickClamped = false;
        perfTickLastMs = measureLvglElapsedMs(lastLvglTickUs, tickClamped);
        if (tickClamped) {
            perfTickClampFrames += 1U;
        }
        g_lvglPort.tick(perfTickLastMs);
        const int64_t handlerStartUs = esp_timer_get_time();
        // Both pages are cached. A new page can preempt the slide in rebuildUi.
        if (!slide.frame) g_lvglPort.taskHandler();
        if (slide.frame) {
            if (slide.frame == 1) frameWakeTick = xTaskGetTickCount();
            presentSlide();
        }
        publishDiagSnapshot();
        const int64_t handlerElapsedUs = esp_timer_get_time() - handlerStartUs;
#ifdef C5_DIAGNOSTICS
        if (marker) testFrames += g_completedFrames - completedBefore;
        if (menuAwaitingFrame && (g_completedFrames > completedBefore || slide.frame)) {
            if (menuSampleCount < std::size(menuStepSamples)) {
                menuStepSamples[menuSampleCount++] = static_cast<std::uint32_t>(
                    std::max<int64_t>(0, esp_timer_get_time() - menuStepTriggerUs));
            }
            menuAwaitingFrame = false;
        }
#endif
        perfHandlerLastUs = static_cast<std::uint32_t>(std::max<int64_t>(0, handlerElapsedUs));
        perfHandlerMaxUs = std::max(perfHandlerMaxUs, perfHandlerLastUs);
        if (perfHandlerLastUs >= kSlowFrameHandlerUs) {
            perfSlowFrames += 1U;
        }
        perfHandlerTotalUs += perfHandlerLastUs;
        perfFrames += 1U;
        const int64_t reportNowUs = esp_timer_get_time();
        flushPendingSettingsSave();
        if ((reportNowUs - perfLastReportUs) >= 1000000) {
            const std::uint8_t configuredBrightness = copyAppState().settings.brightness;
            if (!g_startupUiHidden && g_appliedBrightness == 0U && configuredBrightness > 0U) {
                applyDisplayBrightness(configuredBrightness);
            }
            const std::uint32_t avgUs =
                (perfFrames == 0U) ? 0U : static_cast<std::uint32_t>(perfHandlerTotalUs / perfFrames);
            withAppState([&](AppState &s) {
                s.uiFramesPerSec = static_cast<std::uint32_t>(
                    (1000000LL * g_completedFrames + (reportNowUs - perfLastReportUs)/2) /
                    (reportNowUs - perfLastReportUs));
                s.uiLoopFrames = perfFrames;
                s.uiFlushErrors = g_flushErrors;
                s.uiHandlerLastUs = perfHandlerLastUs;
                s.uiHandlerAvgUs = avgUs;
                s.uiHandlerMaxUs = perfHandlerMaxUs;
                s.uiSlowFramesPerSec = perfSlowFrames;
                s.uiTickLastMs = perfTickLastMs;
                s.uiTickClampFramesPerSec = perfTickClampFrames;
                s.uiLateFramesPerSec = perfLateFrames;
                s.uiLateMaxMs = perfLateMaxMs;
                s.uiRebuildsPerSec = perfRebuilds;
                s.uiSelectionRefreshesPerSec = perfSelectionRefreshes;
                s.uiHeapFreeBytes = static_cast<std::uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
                s.uiHeapMinFreeBytes = static_cast<std::uint32_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
                lv_mem_monitor_t lvglMemory{};
                lv_mem_monitor(&lvglMemory);
                s.uiLvglFreePct = static_cast<std::uint32_t>(100U - lvglMemory.used_pct);
                s.uiTaskStackMinWords = static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
            });
            ESP_LOGI(kTag,"UI loops=%lu flush=%lu blocks=%lu errors=%lu late=%lu max_us=%lu bus_us=%llu",
                (unsigned long)perfFrames,(unsigned long)g_completedFrames,(unsigned long)g_flushBlocks,
                (unsigned long)g_flushErrors,(unsigned long)perfLateFrames,(unsigned long)perfHandlerMaxUs,
                (unsigned long long)g_busTimeUs);
            g_busTimeUs = 0;
            g_completedFrames = g_flushBlocks = 0;
            perfFrames = 0U;
            perfRebuilds = 0U;
            perfSelectionRefreshes = 0U;
            perfHandlerTotalUs = 0U;
            perfHandlerMaxUs = 0U;
            perfSlowFrames = 0U;
            perfTickClampFrames = 0U;
            perfLateFrames = 0U;
            perfLateMaxMs = 0U;
            perfLastReportUs = reportNowUs;
        }
        if (g_displayFirstFramePending) {
            g_displayFirstFramePending = false;
        }
        if (g_bootMediaPlaybackPending.exchange(false) || assetStorageReady()) {
            bootStorageReady = true;
        }
        const bool bootStorageReadyOrTimeout =
            bootStorageReady || ((esp_timer_get_time() - displayStartUs) >= 1500000LL);
        const bool netReadyOrTimeout =
            isBootNetworkReady() || ((esp_timer_get_time() - displayStartUs) >= 1200000LL);
        if (!g_startupBootMediaHandled && bootStorageReadyOrTimeout && netReadyOrTimeout) {
            playBootMediaIfEnabled();
            g_lastUserInputUs = esp_timer_get_time();
        } else if (!g_startupUiHidden && g_editMode == EditMode::None) {
            const AppState idleState = copyAppState();
            if (idleState.settings.idleTimeoutSec > 0U &&
                idleState.page != ScreenPage::Status && idleState.page != ScreenPage::MediaPreview &&
                g_lastUserInputUs > 0 &&
                (esp_timer_get_time() - g_lastUserInputUs) >=
                    static_cast<std::int64_t>(idleState.settings.idleTimeoutSec) * 1000000LL) {
                setPage(ScreenPage::Status);
            }
        }
        frameFraction += configTICK_RATE_HZ;
        const TickType_t interval = frameFraction / kFrameRate;
        frameFraction %= kFrameRate;
        const TickType_t nowTick = xTaskGetTickCount();
        // Overrun frames already spent the whole budget. Do not add a fresh
        // 16 ms wait on top, or replay a backlog of missed frames.
        if (nowTick - frameWakeTick > 2 * interval) frameWakeTick = nowTick - interval + 1;
        vTaskDelayUntil(&frameWakeTick, interval);
    }
}

void controlTask(void *)
{
    ControlAction action{};
    while (true) {
        if ((g_controlQueue != nullptr) && (xQueueReceive(g_controlQueue, &action, pdMS_TO_TICKS(50)) == pdTRUE)) {
            switch (action.type) {
            case ControlActionType::WifiReconnect:
                static_cast<void>(reconnectWifiSta(action.band));
                break;
            case ControlActionType::ApplyWifi:
                static_cast<void>(applyWifiMode(action.wifiMode, action.band));
                break;
            case ControlActionType::ApplyUartBaud:
                static_cast<void>(reinitUartBridge(action.baud));
                break;
            case ControlActionType::ApplyCan:
                static_cast<void>(reinitCanBridge());
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void initEncoderInput()
{
    const std::uint8_t a = g_encoderA.read() ? 1U : 0U;
    const std::uint8_t b = g_encoderB.read() ? 1U : 0U;
    const std::uint8_t state = static_cast<std::uint8_t>((a << 1U) | b);
    g_encRawState = state;
    g_encStableState = state;
    g_encLastStableState = state;
    g_encSameSamples = 0U;
    g_encAccum = 0;
    g_encoderStepsPending = 0;
    g_encoderIgnoreUntilUs = esp_timer_get_time() + static_cast<std::int64_t>(kEncoderStartupIgnoreMs) * 1000LL;
    ESP_LOGI(kTag,
             "enc init siq02 poll-1ms a=%u b=%u state=%u ignore_ms=%lu",
             static_cast<unsigned>(a),
             static_cast<unsigned>(b),
             static_cast<unsigned>(state),
             static_cast<unsigned long>(kEncoderStartupIgnoreMs));
}

void pollEncoderInput()
{
    constexpr std::uint8_t kStableSamples = 1U;
    constexpr int8_t kTransitionsPerStep = 4;
    static constexpr int8_t kTransition[16] = {
        0, -1, 1, 0,
        1, 0, 0, -1,
        -1, 0, 0, 1,
        0, 1, -1, 0,
    };

    const std::uint8_t a = g_encoderA.read() ? 1U : 0U;
    const std::uint8_t b = g_encoderB.read() ? 1U : 0U;
    const std::uint8_t state = static_cast<std::uint8_t>((a << 1U) | b);
    g_encSamples++;

    if (esp_timer_get_time() < g_encoderIgnoreUntilUs) {
        g_encRawState = state;
        g_encStableState = state;
        g_encLastStableState = state;
        g_encSameSamples = 0U;
        g_encAccum = 0;
        g_encoderStepsPending = 0;
        return;
    }

    if (state == g_encRawState) {
        if (g_encSameSamples < 255U) {
            g_encSameSamples++;
        }
    } else {
        g_encRawState = state;
        g_encSameSamples = 1U;
    }

    if ((g_encSameSamples < kStableSamples) || (state == g_encStableState)) {
        return;
    }

    const std::uint8_t previous = g_encStableState;
    g_encStableState = state;
    g_encStableTransitions++;
    const int8_t delta = kTransition[(previous << 2U) | state];
    g_encLastDelta = delta;

    if (delta == 0) {
        g_encAccum = 0;
        g_encReject++;
        return;
    }
    if ((g_encAccum > 0 && delta < 0) || (g_encAccum < 0 && delta > 0)) {
        g_encAccum = 0;
    }
    g_encAccum = static_cast<int8_t>(g_encAccum + delta);

    if (g_encAccum >= kTransitionsPerStep) {
        g_encAccum = 0;
        g_encEmitCw++;
        g_encoderStepsPending.fetch_sub(1, std::memory_order_relaxed);
    } else if (g_encAccum <= -kTransitionsPerStep) {
        g_encAccum = 0;
        g_encEmitCcw++;
        g_encoderStepsPending.fetch_add(1, std::memory_order_relaxed);
    }
}

void encoderPollTimerCallback(void *)
{
    pollEncoderInput();
}

void startEncoderPollTimer()
{
    if (g_encoderPollTimer != nullptr) {
        return;
    }

    const esp_timer_create_args_t timerArgs = {
        .callback = &encoderPollTimerCallback,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "enc_poll",
        .skip_unhandled_events = true,
    };
    const esp_err_t createStatus = esp_timer_create(&timerArgs, &g_encoderPollTimer);
    if (createStatus != ESP_OK) {
        ESP_LOGE(kTag, "encoder poll timer create failed err=%d", static_cast<int>(createStatus));
        return;
    }
    const esp_err_t startStatus = esp_timer_start_periodic(g_encoderPollTimer, 1000);
    if (startStatus != ESP_OK) {
        ESP_LOGE(kTag, "encoder poll timer start failed err=%d", static_cast<int>(startStatus));
        static_cast<void>(esp_timer_delete(g_encoderPollTimer));
        g_encoderPollTimer = nullptr;
    }
}

void buttonTask(void *)
{
    bool lastEncSw = false;
    bool lastKey = false;
    bool rawEncSwPrev = false;
    bool rawKeyPrev = false;
    bool encSwLongSent = false;
    bool keyLongSent = false;
    bool comboPinoutSent = false;
    TickType_t encSwRawTick = 0;
    TickType_t keyRawTick = 0;
    TickType_t encSwDownTick = 0;
    TickType_t keyDownTick = 0;
    initEncoderInput();
    startEncoderPollTimer();
    ESP_LOGI(kTag, "input task start siq02 poll-1ms A=IO8 B=IO7 enc_sw=IO24 key=IO27");
    std::int32_t totalStepsConsumed = 0;
    while (true) {
        const std::int32_t steps = g_encoderStepsPending.exchange(0, std::memory_order_relaxed);
        for (std::int32_t i = 0; i < std::abs(steps); ++i) {
            if (steps > 0) {
                totalStepsConsumed++;
                pushEvent(UiEvent::Next);
            } else {
                totalStepsConsumed--;
                pushEvent(UiEvent::Prev);
            }
        }

        const TickType_t now = xTaskGetTickCount();
        const bool rawEncSw = !g_encoderSwitch.read();
        const bool rawKey = !g_key1.read();
        if (rawEncSw != rawEncSwPrev) {
            rawEncSwPrev = rawEncSw;
            encSwRawTick = now;
        }
        if (rawKey != rawKeyPrev) {
            rawKeyPrev = rawKey;
            keyRawTick = now;
        }
        const bool encSw = ((now - encSwRawTick) >= pdMS_TO_TICKS(15)) ? rawEncSw : lastEncSw;
        const bool key = ((now - keyRawTick) >= pdMS_TO_TICKS(15)) ? rawKey : lastKey;
        if (encSw && !lastEncSw) {
            encSwDownTick = now;
            encSwLongSent = false;
        }
        if (key && !lastKey) {
            keyDownTick = now;
            keyLongSent = false;
        }

        if (encSw && key && !comboPinoutSent &&
            (now - std::max(encSwDownTick, keyDownTick) >= pdMS_TO_TICKS(40))) {
            comboPinoutSent = true;
            encSwLongSent = true;
            keyLongSent = true;
            ESP_LOGI(kTag, "KEY+ENC_SW pinout");
            pushEvent(UiEvent::Pinout);
        }

        if (!comboPinoutSent && encSw && !encSwLongSent && (now - encSwDownTick >= pdMS_TO_TICKS(700))) {
            encSwLongSent = true;
            ESP_LOGI(kTag, "ENC_SW long/back");
            pushEvent(UiEvent::Back);
        }
        if (!comboPinoutSent && key && !keyLongSent && (now - keyDownTick >= pdMS_TO_TICKS(700))) {
            keyLongSent = true;
            ESP_LOGI(kTag, "KEY long/system");
            pushEvent(UiEvent::SystemMenu);
        }

        if (!encSw && lastEncSw) {
            if (!encSwLongSent) {
                ESP_LOGI(kTag, "ENC_SW click/enter");
                pushEvent(UiEvent::Enter);
            }
        }
        if (!key && lastKey) {
            if (!keyLongSent) {
                ESP_LOGI(kTag, "KEY click/field");
                pushEvent(UiEvent::Field);
            }
        }
        if (!encSw && !key) {
            comboPinoutSent = false;
        }
        lastEncSw = encSw;
        lastKey = key;

        static TickType_t lastDiagTick = 0;
        if ((now - lastDiagTick) >= pdMS_TO_TICKS(2000)) {
            lastDiagTick = now;
            ESP_LOGI(kTag,
                     "ENC_DIAG samples=%ld raw=%u stable=%u same=%u delta=%d acc=%d trans=%ld reject=%ld emit=%ld/%ld pending=%d total=%ld now=%d%d",
                      static_cast<long>(g_encSamples),
                      static_cast<unsigned>(g_encRawState),
                      static_cast<unsigned>(g_encStableState),
                      static_cast<unsigned>(g_encSameSamples),
                      static_cast<int>(g_encLastDelta),
                      static_cast<int>(g_encAccum),
                      static_cast<long>(g_encStableTransitions),
                      static_cast<long>(g_encReject),
                      static_cast<long>(g_encEmitCw),
                      static_cast<long>(g_encEmitCcw),
                      static_cast<int>(g_encoderStepsPending.load(std::memory_order_relaxed)),
                      static_cast<long>(totalStepsConsumed),
                      g_encoderA.read() ? 1 : 0,
                      g_encoderB.read() ? 1 : 0);
        }

        vTaskDelay(1);
    }
}

void statusLedTask(void *)
{
    bool blink = false;
    while (true) {
        const AppState state = copyAppState();
        const std::uint32_t now = xTaskGetTickCount();
        const bool canPulse = (state.lastCanTick != 0U) && ((now - state.lastCanTick) < pdMS_TO_TICKS(120));
        const bool uartPulse = (state.lastUartTick != 0U) && ((now - state.lastUartTick) < pdMS_TO_TICKS(120));
        if (state.wifiStarted) {
            writeLedOutputs(!(canPulse || uartPulse));
            vTaskDelay(pdMS_TO_TICKS(200));
        } else {
            blink = !blink;
            writeLedOutputs(blink);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}

} // namespace wireless_serial
