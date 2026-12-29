#pragma once

#include "vectors/collision/broadphase.hpp"
#include "vectors/math/aabb3.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vectors {

/// 3D Sweep-and-Prune broadphase over persistent AABBs.
///
/// The structure extends the deterministic 2D SAP design to three axes:
/// proxies are swept along X and checked inclusively on Y and Z. ComputePairs
/// emits each overlapping pair once in canonical lexicographic order,
/// independent of proxy insertion order.
class Broadphase3 {
public:
    Broadphase3() = default;

    /// Reserves proxy and sweep storage to avoid allocations during updates.
    void Reserve(std::size_t proxyCount);

    void Clear() noexcept;

    /// Adds a proxy with a valid AABB3. Returns false for invalid AABBs or duplicate ids.
    [[nodiscard]] bool AddProxy(std::uint32_t id, const AABB3& aabb);

    /// Updates an existing proxy. Returns false when the id is unknown or the AABB is invalid.
    [[nodiscard]] bool UpdateProxy(std::uint32_t id, const AABB3& aabb);

    /// Removes an existing proxy. Returns false when the id is unknown.
    [[nodiscard]] bool RemoveProxy(std::uint32_t id);

    [[nodiscard]] bool ContainsProxy(std::uint32_t id) const noexcept;
    [[nodiscard]] std::size_t ProxyCount() const noexcept;

    /// Clears outPairs, appends every overlapping pair once in canonical order.
    void ComputePairs(std::vector<PairKey>& outPairs) const;

private:
    struct Proxy {
        std::uint32_t id = 0U;
        AABB3 aabb{};
    };

    std::vector<Proxy> proxies_;
    std::vector<std::uint32_t> sortedIds_;
    mutable std::vector<std::size_t> order_;
};

} // namespace vectors
