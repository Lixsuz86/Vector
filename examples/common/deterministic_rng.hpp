#pragma once

#include <cstdint>

namespace vectors::examples {

/// Small, portable SplitMix64 generator for reproducible example scenes.
/// This is example/test infrastructure, not part of the physics core.
class DeterministicRng {
public:
    explicit constexpr DeterministicRng(std::uint64_t seed) noexcept : state_(seed) {}

    [[nodiscard]] constexpr std::uint64_t NextU64() noexcept {
        state_ += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state_;
        z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31U);
    }

    /// Returns a value in [0, bound). Returns 0 when bound is 0.
    [[nodiscard]] constexpr std::uint64_t NextBelow(std::uint64_t bound) noexcept {
        if (bound == 0U) {
            return 0U;
        }
        const std::uint64_t threshold = (0ULL - bound) % bound;
        while (true) {
            const std::uint64_t value = NextU64();
            if (value >= threshold) {
                return value % bound;
            }
        }
    }

    /// Returns a double in [0, 1) using the top 53 bits.
    [[nodiscard]] constexpr double NextUnitDouble() noexcept {
        return static_cast<double>(NextU64() >> 11U) * (1.0 / 9007199254740992.0);
    }

    [[nodiscard]] constexpr std::uint64_t State() const noexcept {
        return state_;
    }

private:
    std::uint64_t state_;
};

} // namespace vectors::examples
