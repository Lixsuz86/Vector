#pragma once

#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace vectors::detail {

/// Little-endian binary writer used by the world snapshot serializer. All
/// multi-byte integers are emitted explicitly so snapshots do not depend on
/// host endianness; Real values are stored as IEEE-754 32-bit bit patterns.
class SnapshotWriter {
public:
    void WriteU8(std::uint8_t value) {
        bytes_.push_back(value);
    }

    void WriteBool(bool value) {
        WriteU8(value ? 1U : 0U);
    }

    void WriteU32(std::uint32_t value) {
        bytes_.push_back(static_cast<std::uint8_t>(value & 0xFFU));
        bytes_.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
        bytes_.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xFFU));
        bytes_.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xFFU));
    }

    void WriteI32(std::int32_t value) {
        WriteU32(static_cast<std::uint32_t>(value));
    }

    void WriteU64(std::uint64_t value) {
        WriteU32(static_cast<std::uint32_t>(value & 0xFFFFFFFFULL));
        WriteU32(static_cast<std::uint32_t>(value >> 32U));
    }

    void WriteReal(Real value) {
        static_assert(sizeof(Real) == sizeof(std::uint32_t));
        WriteU32(std::bit_cast<std::uint32_t>(value));
    }

    void WriteVec2(const Vec2& value) {
        WriteReal(value.x);
        WriteReal(value.y);
    }

    [[nodiscard]] const std::vector<std::uint8_t>& Bytes() const noexcept {
        return bytes_;
    }

    [[nodiscard]] std::vector<std::uint8_t> Take() noexcept {
        return std::move(bytes_);
    }

private:
    std::vector<std::uint8_t> bytes_;
};

/// Bounds-checked reader for snapshot bytes. Once a read fails the reader stays
/// in the failed state and later reads return false.
class SnapshotReader {
public:
    explicit SnapshotReader(std::span<const std::uint8_t> bytes) noexcept : bytes_(bytes) {}

    [[nodiscard]] bool Ok() const noexcept {
        return ok_;
    }

    [[nodiscard]] bool AtEnd() const noexcept {
        return ok_ && offset_ == bytes_.size();
    }

    [[nodiscard]] std::size_t Remaining() const noexcept {
        return offset_ <= bytes_.size() ? bytes_.size() - offset_ : 0U;
    }

    [[nodiscard]] bool Truncated() const noexcept {
        return truncated_;
    }

    bool ReadU8(std::uint8_t& value) {
        if (!Require(1U)) {
            return false;
        }
        value = bytes_[offset_];
        ++offset_;
        return true;
    }

    bool ReadBool(bool& value) {
        std::uint8_t raw = 0U;
        if (!ReadU8(raw) || raw > 1U) {
            ok_ = false;
            return false;
        }
        value = raw != 0U;
        return true;
    }

    bool ReadU32(std::uint32_t& value) {
        if (!Require(4U)) {
            return false;
        }
        value = static_cast<std::uint32_t>(bytes_[offset_]) |
                (static_cast<std::uint32_t>(bytes_[offset_ + 1U]) << 8U) |
                (static_cast<std::uint32_t>(bytes_[offset_ + 2U]) << 16U) |
                (static_cast<std::uint32_t>(bytes_[offset_ + 3U]) << 24U);
        offset_ += 4U;
        return true;
    }

    bool ReadI32(std::int32_t& value) {
        std::uint32_t raw = 0U;
        if (!ReadU32(raw)) {
            return false;
        }
        value = static_cast<std::int32_t>(raw);
        return true;
    }

    bool ReadU64(std::uint64_t& value) {
        std::uint32_t low = 0U;
        std::uint32_t high = 0U;
        if (!ReadU32(low) || !ReadU32(high)) {
            return false;
        }
        value = static_cast<std::uint64_t>(low) | (static_cast<std::uint64_t>(high) << 32U);
        return true;
    }

    bool ReadReal(Real& value) {
        std::uint32_t raw = 0U;
        if (!ReadU32(raw)) {
            return false;
        }
        value = std::bit_cast<Real>(raw);
        return true;
    }

    bool ReadVec2(Vec2& value) {
        return ReadReal(value.x) && ReadReal(value.y);
    }

    bool SkipBytes(std::size_t count) {
        if (!Require(count)) {
            return false;
        }
        offset_ += count;
        return true;
    }

    void Fail() noexcept {
        ok_ = false;
    }

private:
    bool Require(std::size_t count) noexcept {
        if (!ok_) {
            return false;
        }
        if (count > Remaining()) {
            ok_ = false;
            truncated_ = true;
            return false;
        }
        return true;
    }

    std::span<const std::uint8_t> bytes_;
    std::size_t offset_ = 0U;
    bool ok_ = true;
    bool truncated_ = false;
};

[[nodiscard]] inline std::uint64_t SnapshotChecksum(std::span<const std::uint8_t> bytes) noexcept {
    std::uint64_t hash = 14695981039346656037ULL;
    for (const std::uint8_t byte : bytes) {
        hash ^= static_cast<std::uint64_t>(byte);
        hash *= 1099511628211ULL;
    }
    return hash;
}

} // namespace vectors::detail
