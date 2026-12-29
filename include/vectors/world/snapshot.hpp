#pragma once

#include <cstdint>

namespace vectors {

/// Current version of the in-memory world snapshot format.
inline constexpr std::uint32_t kSnapshotFormatVersion = 1U;

/// Error codes returned by World::LoadSnapshot.
enum class SnapshotError : std::uint8_t {
    None,
    InvalidFormat,
    UnsupportedVersion,
    TruncatedData,
    InvalidData,
};

/// Result of World::LoadSnapshot. On any error the world is left unchanged.
struct SnapshotLoadResult {
    SnapshotError error = SnapshotError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == SnapshotError::None;
    }
};

[[nodiscard]] const char* SnapshotErrorName(SnapshotError error) noexcept;

} // namespace vectors
