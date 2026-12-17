#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace wireless_serial {

struct UartFrameConfig {
    static constexpr std::size_t kMarkerSize = 16U;
    bool enabled = false;
    std::uint8_t headLen = 2U;
    std::uint8_t headBytes[kMarkerSize] = {0xAA, 0x55};
    std::uint8_t tailLen = 2U;
    std::uint8_t tailBytes[kMarkerSize] = {0x0D, 0x0A};

    bool valid() const
    {
        return headLen > 0U && headLen <= kMarkerSize && tailLen > 0U && tailLen <= kMarkerSize;
    }

    bool operator==(const UartFrameConfig &other) const
    {
        return enabled == other.enabled && headLen == other.headLen && tailLen == other.tailLen &&
               std::memcmp(headBytes, other.headBytes, kMarkerSize) == 0 &&
               std::memcmp(tailBytes, other.tailBytes, kMarkerSize) == 0;
    }

    // One NVS blob keeps the two delimiters and the enable flag together.
    using Record = std::array<std::uint8_t, 3U + 2U * kMarkerSize>;

    Record encode() const
    {
        Record record{};
        record[0] = enabled;
        record[1] = headLen;
        record[2] = tailLen;
        std::memcpy(record.data() + 3U, headBytes, kMarkerSize);
        std::memcpy(record.data() + 3U + kMarkerSize, tailBytes, kMarkerSize);
        return record;
    }

    bool decode(const Record &record)
    {
        UartFrameConfig config{};
        config.enabled = record[0] != 0U;
        config.headLen = record[1];
        config.tailLen = record[2];
        if (record[0] > 1U || !config.valid()) {
            return false;
        }
        std::memcpy(config.headBytes, record.data() + 3U, kMarkerSize);
        std::memcpy(config.tailBytes, record.data() + 3U + kMarkerSize, kMarkerSize);
        *this = config;
        return true;
    }
};

class UartFrameParser {
public:
    static constexpr std::size_t kMaxPayload = 512U;

    struct Counts {
        std::uint32_t frames = 0U;
        std::uint32_t overflows = 0U;
    };

    bool configure(const UartFrameConfig &config)
    {
        if (config == config_) {
            return false;
        }
        config_ = config;
        reset();
        return true;
    }

    void reset()
    {
        inFrame_ = false;
        used_ = 0U;
    }

    template <typename Emit>
    Counts feed(const std::uint8_t *bytes, std::size_t length, Emit &&emit)
    {
        Counts counts{};
        if (!config_.enabled || !config_.valid() || !bytes) {
            return counts;
        }
        const std::size_t tail = config_.tailLen;
        for (std::size_t i = 0; i < length; ++i) {
            if (!inFrame_) {
                seekHead(bytes[i]);
                continue;
            }
            // Treat an embedded header as data. The first complete tail closes the frame.
            pending_[used_++] = bytes[i];
            if (used_ >= tail && bytes[i] == config_.tailBytes[tail - 1U] &&
                std::memcmp(pending_.data() + used_ - tail, config_.tailBytes, tail) == 0) {
                emit(pending_.data(), used_ - tail);
                ++counts.frames;
                reset();
            } else if (used_ == kMaxPayload + tail) {
                ++counts.overflows;
                recover();
            }
        }
        return counts;
    }

private:
    UartFrameConfig config_{};
    std::array<std::uint8_t, kMaxPayload + UartFrameConfig::kMarkerSize> pending_{};
    std::size_t used_ = 0U;
    bool inFrame_ = false;

    void seekHead(std::uint8_t byte)
    {
        if (!used_ && byte != config_.headBytes[0]) {
            return;
        }
        pending_[used_++] = byte;
        // Keep overlapping prefixes (e.g. AA AA AA 55 with head AA AA 55).
        while (used_ && std::memcmp(pending_.data(), config_.headBytes, used_) != 0) {
            --used_;
            std::memmove(pending_.data(), pending_.data() + 1U, used_);
        }
        if (used_ == config_.headLen) {
            used_ = 0U;
            inFrame_ = true;
        }
    }

    void recover()
    {
        // A new frame may have started before the missing tail was detected.
        const std::size_t head = config_.headLen;
        for (std::size_t end = used_; end >= head; --end) {
            if (std::memcmp(pending_.data() + end - head, config_.headBytes, head) == 0) {
                used_ -= end;
                std::memmove(pending_.data(), pending_.data() + end, used_);
                return;
            }
        }
        const std::size_t length = used_;
        reset();
        for (std::size_t i = length - (head - 1U); i < length; ++i) {
            seekHead(pending_[i]);
        }
    }
};

} // namespace wireless_serial
