#pragma once

#include <string_view>

namespace vectors {

inline constexpr int kVersionMajor = 1;
inline constexpr int kVersionMinor = 0;
inline constexpr int kVersionPatch = 0;

/// Returns the library version as "major.minor.patch".
[[nodiscard]] std::string_view VersionString() noexcept;

} // namespace vectors
