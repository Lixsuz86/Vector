#pragma once

#include "vectors/world/snapshot.hpp"
#include "vectors/world/world.hpp"

#include <cstdint>
#include <string>

namespace vectors::tools {

/// Largest snapshot file accepted by LoadSnapshotFile (64 MiB). Bounds memory
/// use when opening untrusted files; real 2D worlds are well below this size.
inline constexpr std::uint64_t kMaxSnapshotFileBytes = 64ULL * 1024ULL * 1024ULL;

enum class SnapshotIoError : std::uint8_t {
    None,
    OpenFailed,
    ReadFailed,
    WriteFailed,
    FileTooLarge,
    InvalidSnapshot,
};

struct SnapshotIoResult {
    SnapshotIoError error = SnapshotIoError::None;
    /// Detailed core validation error when error == InvalidSnapshot.
    SnapshotError snapshotError = SnapshotError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == SnapshotIoError::None;
    }
};

[[nodiscard]] const char* SnapshotIoErrorName(SnapshotIoError error) noexcept;

/// Writes World::SaveSnapshot bytes to `path` as a raw binary file. File I/O
/// lives in the tools layer so the physics core stays headless and buffer-only.
[[nodiscard]] SnapshotIoResult SaveSnapshotFile(const World& world, const std::string& path);

/// Reads a snapshot file produced by SaveSnapshotFile and loads it into `world`.
/// On any file or validation error the world is left unchanged.
[[nodiscard]] SnapshotIoResult LoadSnapshotFile(World& world, const std::string& path);

} // namespace vectors::tools
