#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace wireless_serial {

enum class FixedSampleType : std::uint8_t {
    Uint8 = 0U,
    Int8 = 1U,
    Uint16 = 2U,
    Int16 = 3U,
    Uint32 = 4U,
    Int32 = 5U,
    Float32 = 6U,
};

inline std::size_t fixedSampleTypeSize(FixedSampleType type)
{
    switch (type) {
    case FixedSampleType::Uint8:
    case FixedSampleType::Int8:
        return 1U;
    case FixedSampleType::Uint16:
    case FixedSampleType::Int16:
        return 2U;
    case FixedSampleType::Uint32:
    case FixedSampleType::Int32:
    case FixedSampleType::Float32:
    default:
        return 4U;
    }
}

inline void appendA55aFrame(const float *values, std::size_t count, std::uint8_t *out, std::size_t &outLen)
{
    const std::uint16_t payloadBytes = static_cast<std::uint16_t>(count * 4U);
    out[0] = 0xA5U;
    out[1] = 0x5AU;
    out[2] = static_cast<std::uint8_t>(count);
    out[3] = 0U;
    out[4] = static_cast<std::uint8_t>(payloadBytes & 0xFFU);
    out[5] = static_cast<std::uint8_t>((payloadBytes >> 8U) & 0xFFU);
    for (std::size_t i = 0U; i < count; ++i) {
        std::memcpy(out + 6U + (i * 4U), &values[i], 4U);
    }
    std::uint8_t sum = 0U;
    const std::size_t sumEnd = 6U + payloadBytes;
    for (std::size_t i = 2U; i < sumEnd; ++i) {
        sum = static_cast<std::uint8_t>(sum + out[i]);
    }
    out[sumEnd] = sum;
    outLen = sumEnd + 1U;
}

class TextToA55aConverter {
public:
    static constexpr std::size_t kMaxLineBytes = 512U;
    static constexpr std::size_t kMaxChannels = 32U;
    static constexpr std::size_t kMaxLabelLen = 16U;

    std::uint32_t parseErrors = 0U;
    std::uint32_t overflowDrops = 0U;
    std::uint32_t labelMismatches = 0U;
    std::uint32_t framesEmitted = 0U;
    std::uint8_t lockedChannels = 0U;

    void reset()
    {
        used_ = 0U;
        overflowing_ = false;
        labelsLocked_ = false;
        lockedChannels = 0U;
        for (auto &lbl : lockedLabels_) {
            lbl[0] = '\0';
        }
    }

    template <typename EmitFn>
    void feed(const std::uint8_t *data, std::size_t length, EmitFn &&emit)
    {
        if (data == nullptr || length == 0U) {
            return;
        }
        for (std::size_t i = 0U; i < length; ++i) {
            const char ch = static_cast<char>(data[i]);
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                if (overflowing_) {
                    overflowing_ = false;
                    used_ = 0U;
                    continue;
                }
                if (used_ > 0U) {
                    line_[used_] = '\0';
                    processLine(line_.data(), used_, emit);
                    used_ = 0U;
                }
                continue;
            }
            if (overflowing_) {
                continue;
            }
            if (used_ >= kMaxLineBytes) {
                overflowing_ = true;
                used_ = 0U;
                overflowDrops += 1U;
                parseErrors += 1U;
                continue;
            }
            line_[used_++] = ch;
        }
    }

private:
    std::array<char, kMaxLineBytes + 1U> line_{};
    std::size_t used_ = 0U;
    bool overflowing_ = false;
    bool labelsLocked_ = false;
    std::array<std::array<char, kMaxLabelLen>, kMaxChannels> lockedLabels_{};

    static bool isSpace(char c)
    {
        return c == ' ' || c == '\t';
    }

    template <typename EmitFn>
    void processLine(const char *line, std::size_t len, EmitFn &&emit)
    {
        std::array<float, kMaxChannels> values{};
        std::array<std::array<char, kMaxLabelLen>, kMaxChannels> labels{};
        std::size_t count = 0U;
        bool hasAnyLabel = false;
        bool allHaveLabels = true;

        std::size_t pos = 0U;
        while (pos <= len) {
            std::size_t comma = pos;
            while (comma < len && line[comma] != ',') {
                ++comma;
            }
            if (count >= kMaxChannels) {
                parseErrors += 1U;
                return;
            }

            std::size_t start = pos;
            std::size_t end = comma;
            while (start < end && isSpace(line[start])) {
                ++start;
            }
            while (end > start && isSpace(line[end - 1U])) {
                --end;
            }
            if (start >= end) {
                parseErrors += 1U;
                return;
            }

            std::size_t colon = end;
            for (std::size_t k = start; k < end; ++k) {
                if (line[k] == ':') {
                    colon = k;
                    break;
                }
            }

            std::size_t valStart = start;
            if (colon < end) {
                hasAnyLabel = true;
                std::size_t lStart = start;
                std::size_t lEnd = colon;
                while (lStart < lEnd && isSpace(line[lStart])) {
                    ++lStart;
                }
                while (lEnd > lStart && isSpace(line[lEnd - 1U])) {
                    --lEnd;
                }
                const std::size_t lLen = std::min<std::size_t>(lEnd - lStart, kMaxLabelLen - 1U);
                if (lLen == 0U) {
                    parseErrors += 1U;
                    return;
                }
                std::memcpy(labels[count].data(), line + lStart, lLen);
                labels[count][lLen] = '\0';
                valStart = colon + 1U;
                while (valStart < end && isSpace(line[valStart])) {
                    ++valStart;
                }
                if (valStart >= end) {
                    parseErrors += 1U;
                    return;
                }
            } else {
                allHaveLabels = false;
                labels[count][0] = '\0';
            }

            char numBuf[48]{};
            const std::size_t nLen = end - valStart;
            if (nLen == 0U || nLen >= sizeof(numBuf)) {
                parseErrors += 1U;
                return;
            }
            std::memcpy(numBuf, line + valStart, nLen);
            numBuf[nLen] = '\0';

            char *parseEnd = nullptr;
            const float val = std::strtof(numBuf, &parseEnd);
            if (parseEnd == numBuf || *parseEnd != '\0' || !std::isfinite(val)) {
                parseErrors += 1U;
                return;
            }

            values[count++] = val;
            if (comma >= len) {
                break;
            }
            pos = comma + 1U;
        }

        if (count == 0U) {
            parseErrors += 1U;
            return;
        }
        if (hasAnyLabel && !allHaveLabels) {
            labelMismatches += 1U;
            parseErrors += 1U;
            return;
        }

        if (!labelsLocked_) {
            if (hasAnyLabel) {
                labelsLocked_ = true;
                lockedChannels = static_cast<std::uint8_t>(count);
                for (std::size_t i = 0U; i < count; ++i) {
                    std::memcpy(lockedLabels_[i].data(), labels[i].data(), kMaxLabelLen);
                }
            }
        } else {
            if (!hasAnyLabel || count != lockedChannels) {
                labelMismatches += 1U;
                parseErrors += 1U;
                return;
            }
            for (std::size_t i = 0U; i < count; ++i) {
                if (std::strcmp(lockedLabels_[i].data(), labels[i].data()) != 0) {
                    labelMismatches += 1U;
                    parseErrors += 1U;
                    return;
                }
            }
        }

        std::array<std::uint8_t, (kMaxChannels * 4U) + 8U> out{};
        std::size_t outLen = 0U;
        appendA55aFrame(values.data(), count, out.data(), outLen);
        framesEmitted += 1U;
        emit(out.data(), outLen);
    }
};

struct FixedBinaryTemplate {
    std::uint8_t frameLen = 8U;
    FixedSampleType sampleType = FixedSampleType::Uint8;
    std::uint8_t channels = 8U;
    bool bigEndian = false;
    std::uint8_t syncLen = 0U;
    std::array<std::uint8_t, 4> syncBytes{};
    std::uint8_t tailLen = 0U;
    std::array<std::uint8_t, 4> tailBytes{};

    bool isValid() const
    {
        if (frameLen == 0U || frameLen > 64U || channels == 0U || channels > 32U || syncLen > 4U || tailLen > 4U) {
            return false;
        }
        const std::size_t needed = static_cast<std::size_t>(syncLen) +
                                   static_cast<std::size_t>(channels) * fixedSampleTypeSize(sampleType) +
                                   static_cast<std::size_t>(tailLen);
        return needed <= static_cast<std::size_t>(frameLen);
    }
};

inline bool decodeSampleScalar(const std::uint8_t *src, FixedSampleType type, bool bigEndian, float &out)
{
    auto read16 = [&]() -> std::uint16_t {
        return bigEndian ? static_cast<std::uint16_t>((static_cast<std::uint16_t>(src[0]) << 8U) | src[1])
                         : static_cast<std::uint16_t>((static_cast<std::uint16_t>(src[1]) << 8U) | src[0]);
    };
    auto read32 = [&]() -> std::uint32_t {
        return bigEndian
                   ? ((static_cast<std::uint32_t>(src[0]) << 24U) | (static_cast<std::uint32_t>(src[1]) << 16U) |
                      (static_cast<std::uint32_t>(src[2]) << 8U) | static_cast<std::uint32_t>(src[3]))
                   : ((static_cast<std::uint32_t>(src[3]) << 24U) | (static_cast<std::uint32_t>(src[2]) << 16U) |
                      (static_cast<std::uint32_t>(src[1]) << 8U) | static_cast<std::uint32_t>(src[0]));
    };

    switch (type) {
    case FixedSampleType::Uint8:
        out = static_cast<float>(src[0]);
        return true;
    case FixedSampleType::Int8:
        out = static_cast<float>(static_cast<std::int8_t>(src[0]));
        return true;
    case FixedSampleType::Uint16:
        out = static_cast<float>(read16());
        return true;
    case FixedSampleType::Int16:
        out = static_cast<float>(static_cast<std::int16_t>(read16()));
        return true;
    case FixedSampleType::Uint32:
        out = static_cast<float>(read32());
        return true;
    case FixedSampleType::Int32:
        out = static_cast<float>(static_cast<std::int32_t>(read32()));
        return true;
    case FixedSampleType::Float32: {
        const std::uint32_t raw = read32();
        float f = 0.0f;
        std::memcpy(&f, &raw, 4U);
        if (!std::isfinite(f)) {
            return false;
        }
        out = f;
        return true;
    }
    default:
        return false;
    }
}

class FixedBinaryToA55aConverter {
public:
    std::uint32_t syncDrops = 0U;
    std::uint32_t parseErrors = 0U;
    std::uint32_t framesEmitted = 0U;

    void reset()
    {
        used_ = 0U;
    }

    template <typename EmitFn>
    void feed(const std::uint8_t *data, std::size_t length, const FixedBinaryTemplate &tpl, EmitFn &&emit)
    {
        if (data == nullptr || length == 0U || !tpl.isValid()) {
            return;
        }
        const std::size_t elemSize = fixedSampleTypeSize(tpl.sampleType);
        std::size_t offset = 0U;
        while (offset < length) {
            const std::size_t avail = buf_.size() - used_;
            const std::size_t copy = std::min<std::size_t>(avail, length - offset);
            std::memcpy(buf_.data() + used_, data + offset, copy);
            used_ += copy;
            offset += copy;

            while (used_ >= tpl.frameLen) {
                if (tpl.syncLen > 0U) {
                    if (std::memcmp(buf_.data(), tpl.syncBytes.data(), tpl.syncLen) != 0) {
                        std::memmove(buf_.data(), buf_.data() + 1U, used_ - 1U);
                        used_ -= 1U;
                        syncDrops += 1U;
                        continue;
                    }
                }
                if (tpl.tailLen > 0U) {
                    const std::size_t tailOffset = static_cast<std::size_t>(tpl.frameLen) - static_cast<std::size_t>(tpl.tailLen);
                    if (std::memcmp(buf_.data() + tailOffset, tpl.tailBytes.data(), tpl.tailLen) != 0) {
                        std::memmove(buf_.data(), buf_.data() + 1U, used_ - 1U);
                        used_ -= 1U;
                        syncDrops += 1U;
                        continue;
                    }
                }
                std::array<float, 32> values{};
                bool ok = true;
                for (std::uint8_t ch = 0U; ch < tpl.channels; ++ch) {
                    const std::size_t bytePos = static_cast<std::size_t>(tpl.syncLen) + static_cast<std::size_t>(ch) * elemSize;
                    if (!decodeSampleScalar(buf_.data() + bytePos, tpl.sampleType, tpl.bigEndian, values[ch])) {
                        ok = false;
                        break;
                    }
                }
                if (ok) {
                    std::array<std::uint8_t, (32U * 4U) + 8U> out{};
                    std::size_t outLen = 0U;
                    appendA55aFrame(values.data(), tpl.channels, out.data(), outLen);
                    framesEmitted += 1U;
                    emit(out.data(), outLen);
                    const std::size_t rem = used_ - tpl.frameLen;
                    if (rem > 0U) {
                        std::memmove(buf_.data(), buf_.data() + tpl.frameLen, rem);
                    }
                    used_ = rem;
                } else {
                    parseErrors += 1U;
                    const std::size_t shift = (tpl.syncLen > 0U || tpl.tailLen > 0U) ? 1U : tpl.frameLen;
                    const std::size_t rem = used_ - shift;
                    if (rem > 0U) {
                        std::memmove(buf_.data(), buf_.data() + shift, rem);
                    }
                    used_ = rem;
                }
            }
        }
    }

private:
    std::array<std::uint8_t, 256> buf_{};
    std::size_t used_ = 0U;
};

struct CanDatagramRecord {
    std::uint64_t timestampUs = 0ULL;
    std::uint32_t frameSeq = 0U;
    std::uint32_t id = 0U;
    std::uint8_t bus = 0U;
    bool extended = false;
    bool remote = false;
    bool fd = false;
    bool brs = false;
    bool esi = false;
    std::uint8_t rawDlc = 0U;
    std::uint8_t payloadLen = 0U;
    std::array<std::uint8_t, 64> data{};
};

class CanDatagramBuilder {
public:
    static constexpr std::size_t kHeaderSize = 16U;
    static constexpr std::size_t kMaxDatagramBytes = 1200U;
    static constexpr std::uint64_t kMaxHoldUs = 2000ULL;

    void reset(std::uint32_t sessionId)
    {
        sessionId_ = sessionId;
        pktSeq_ = 0U;
        count_ = 0U;
        used_ = kHeaderSize;
        firstFrameUs_ = 0ULL;
    }

    std::size_t pendingCount() const { return count_; }
    std::size_t pendingBytes() const { return count_ == 0U ? 0U : used_; }

    template <typename SendFn>
    void push(const CanDatagramRecord &rec, SendFn &&send)
    {
        const std::uint8_t pLen = rec.remote ? 0U : std::min<std::uint8_t>(rec.payloadLen, 64U);
        const std::size_t recSize = 20U + static_cast<std::size_t>(pLen);
        if (count_ > 0U && (used_ + recSize > kMaxDatagramBytes)) {
            flush(send);
        }
        if (count_ == 0U) {
            used_ = kHeaderSize;
            firstFrameUs_ = rec.timestampUs;
        }
        writeU64Le(buf_.data() + used_, rec.timestampUs);
        writeU32Le(buf_.data() + used_ + 8U, rec.frameSeq);
        writeU32Le(buf_.data() + used_ + 12U, rec.id);
        buf_[used_ + 16U] = rec.bus;
        std::uint8_t flags = 0U;
        if (rec.extended) flags |= (1U << 0U);
        if (rec.remote) flags |= (1U << 1U);
        if (rec.fd) flags |= (1U << 2U);
        if (rec.brs) flags |= (1U << 3U);
        if (rec.esi) flags |= (1U << 4U);
        buf_[used_ + 17U] = flags;
        buf_[used_ + 18U] = rec.rawDlc;
        buf_[used_ + 19U] = pLen;
        if (pLen > 0U) {
            std::memcpy(buf_.data() + used_ + 20U, rec.data.data(), pLen);
        }
        used_ += recSize;
        count_ += 1U;
        if (used_ >= kMaxDatagramBytes) {
            flush(send);
        }
    }

    template <typename SendFn>
    void flushIfAged(std::uint64_t nowUs, SendFn &&send)
    {
        if (count_ > 0U && nowUs >= firstFrameUs_ && (nowUs - firstFrameUs_) >= kMaxHoldUs) {
            flush(send);
        }
    }

    template <typename SendFn>
    void flush(SendFn &&send)
    {
        if (count_ == 0U) {
            return;
        }
        buf_[0] = 'R';
        buf_[1] = 'C';
        buf_[2] = 'A';
        buf_[3] = 'N';
        buf_[4] = 1U;
        buf_[5] = 0U;
        writeU16Le(buf_.data() + 6U, count_);
        writeU32Le(buf_.data() + 8U, sessionId_);
        writeU32Le(buf_.data() + 12U, pktSeq_++);
        send(buf_.data(), used_);
        count_ = 0U;
        used_ = kHeaderSize;
        firstFrameUs_ = 0ULL;
    }

private:
    std::array<std::uint8_t, kMaxDatagramBytes> buf_{};
    std::size_t used_ = kHeaderSize;
    std::uint16_t count_ = 0U;
    std::uint32_t sessionId_ = 1U;
    std::uint32_t pktSeq_ = 0U;
    std::uint64_t firstFrameUs_ = 0ULL;

    static void writeU16Le(std::uint8_t *dst, std::uint16_t v)
    {
        dst[0] = static_cast<std::uint8_t>(v & 0xFFU);
        dst[1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
    }

    static void writeU32Le(std::uint8_t *dst, std::uint32_t v)
    {
        dst[0] = static_cast<std::uint8_t>(v & 0xFFU);
        dst[1] = static_cast<std::uint8_t>((v >> 8U) & 0xFFU);
        dst[2] = static_cast<std::uint8_t>((v >> 16U) & 0xFFU);
        dst[3] = static_cast<std::uint8_t>((v >> 24U) & 0xFFU);
    }

    static void writeU64Le(std::uint8_t *dst, std::uint64_t v)
    {
        for (std::size_t i = 0U; i < 8U; ++i) {
            dst[i] = static_cast<std::uint8_t>((v >> (i * 8U)) & 0xFFULL);
        }
    }
};

struct CanFieldMapping {
    std::uint8_t byteOffset = 0U;
    FixedSampleType sampleType = FixedSampleType::Uint16;
    bool bigEndian = false;
    float scale = 1.0f;
    float bias = 0.0f;
};

struct CanToA55aMapper {
    bool enabled = false;
    std::uint32_t canId = 0U;
    bool extended = false;
    std::uint8_t fieldCount = 0U;
    std::array<CanFieldMapping, 4> fields{};

    template <typename EmitFn>
    bool process(const CanDatagramRecord &rec, EmitFn &&emit) const
    {
        if (!enabled || rec.remote || rec.id != canId || rec.extended != extended || fieldCount == 0U || fieldCount > 4U) {
            return false;
        }
        std::array<float, 4> values{};
        for (std::uint8_t i = 0U; i < fieldCount; ++i) {
            const auto &f = fields[i];
            const std::size_t sz = fixedSampleTypeSize(f.sampleType);
            if (static_cast<std::size_t>(f.byteOffset) + sz > rec.payloadLen) {
                return false;
            }
            float raw = 0.0f;
            if (!decodeSampleScalar(rec.data.data() + f.byteOffset, f.sampleType, f.bigEndian, raw)) {
                return false;
            }
            const float phys = raw * f.scale + f.bias;
            if (!std::isfinite(phys)) {
                return false;
            }
            values[i] = phys;
        }
        std::array<std::uint8_t, (4U * 4U) + 8U> out{};
        std::size_t outLen = 0U;
        appendA55aFrame(values.data(), fieldCount, out.data(), outLen);
        emit(out.data(), outLen);
        return true;
    }
};

} // namespace wireless_serial
