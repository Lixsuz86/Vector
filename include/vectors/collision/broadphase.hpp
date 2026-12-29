#pragma once

#include "vectors/math/aabb2.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vectors {

/// Canonical unordered pair of proxy identifiers: first < second.
struct PairKey {
    std::uint32_t first = 0U;
    std::uint32_t second = 0U;

    friend constexpr bool operator==(const PairKey&, const PairKey&) noexcept = default;
    friend constexpr auto operator<=>(const PairKey&, const PairKey&) noexcept = default;
};

/// Sweep-and-prune broadphase over persistent AABBs.
///
/// ComputePairs emits each overlapping pair once, in canonical lexicographic
/// order, including pairs whose boundaries touch. The output is independent of
/// proxy insertion order.
class Broadphase {
public:
    Broadphase() = default;

    /// Reserves proxy and sweep storage to avoid allocations during updates.
    void Reserve(std::size_t proxyCount);

    void Clear() noexcept;

    /// Adds a proxy with a valid AABB. Returns false for invalid AABBs or duplicate ids.
    [[nodiscard]] bool AddProxy(std::uint32_t id, const AABB2& aabb);

    /// Updates an existing proxy. Returns false when the id is unknown or the AABB is invalid.
    [[nodiscard]] bool UpdateProxy(std::uint32_t id, const AABB2& aabb);

    /// Removes an existing proxy. Returns false when the id is unknown.
    [[nodiscard]] bool RemoveProxy(std::uint32_t id);

    [[nodiscard]] bool ContainsProxy(std::uint32_t id) const noexcept;
    [[nodiscard]] std::size_t ProxyCount() const noexcept;

    /// Clears outPairs, appends every overlapping pair once in canonical order.
    void ComputePairs(std::vector<PairKey>& outPairs) const;

private:
    struct Proxy {
        std::uint32_t id = 0U;
        AABB2 aabb{};
    };

    std::vector<Proxy> proxies_;
    std::vector<std::uint32_t> sortedIds_;
    mutable std::vector<std::size_t> order_;
};

} // namespace vectors
