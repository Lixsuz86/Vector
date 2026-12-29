#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <vectors/collision/broadphase3.hpp>
#include <vectors/math/aabb3.hpp>
#include <vectors/math/real.hpp>

#include "deterministic_rng.hpp"

namespace {

using vectors::AABB3;
using vectors::Broadphase3;
using vectors::PairKey;
using vectors::Real;
using vectors::Vec3;
using vectors::examples::DeterministicRng;

[[nodiscard]] AABB3 MakeBox(Real minX, Real minY, Real minZ, Real maxX, Real maxY, Real maxZ) {
    return AABB3{Vec3{minX, minY, minZ}, Vec3{maxX, maxY, maxZ}};
}

[[nodiscard]] std::vector<PairKey>
BruteForceOracle(const std::vector<std::pair<std::uint32_t, AABB3>>& proxies) {
    std::vector<PairKey> pairs;
    for (std::size_t i = 0U; i < proxies.size(); ++i) {
        for (std::size_t j = i + 1U; j < proxies.size(); ++j) {
            if (proxies[i].second.Overlaps(proxies[j].second)) {
                const std::uint32_t a = proxies[i].first;
                const std::uint32_t b = proxies[j].first;
                pairs.push_back(PairKey{std::min(a, b), std::max(a, b)});
            }
        }
    }
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

} // namespace

TEST_CASE("3D broadphase validates proxy operations", "[collision][broadphase3]") {
    Broadphase3 broadphase;
    broadphase.Reserve(8U);
    REQUIRE(broadphase.ProxyCount() == 0U);
    REQUIRE(broadphase.AddProxy(3U, MakeBox(-1.0F, -1.0F, -1.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE(broadphase.ContainsProxy(3U));
    REQUIRE(broadphase.ProxyCount() == 1U);
    REQUIRE_FALSE(broadphase.AddProxy(3U, MakeBox(0.0F, 0.0F, 0.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.AddProxy(4U, MakeBox(2.0F, 0.0F, 0.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.AddProxy(
        4U, MakeBox(std::numeric_limits<Real>::quiet_NaN(), 0.0F, 0.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.UpdateProxy(99U, MakeBox(0.0F, 0.0F, 0.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.UpdateProxy(3U, MakeBox(0.0F, 0.0F, 2.0F, 1.0F, 1.0F, 1.0F)));
    REQUIRE(broadphase.UpdateProxy(3U, MakeBox(0.0F, 0.0F, -2.0F, 2.0F, 2.0F, 2.0F)));
    REQUIRE_FALSE(broadphase.RemoveProxy(99U));
    REQUIRE(broadphase.RemoveProxy(3U));
    REQUIRE_FALSE(broadphase.ContainsProxy(3U));
    REQUIRE(broadphase.ProxyCount() == 0U);

    REQUIRE(broadphase.AddProxy(1U, MakeBox(0.0F, 0.0F, 0.0F, 1.0F, 1.0F, 1.0F)));
    broadphase.Clear();
    REQUIRE(broadphase.ProxyCount() == 0U);
}

TEST_CASE("3D broadphase emits canonical touching pairs once", "[collision][broadphase3]") {
    Broadphase3 broadphase;
    REQUIRE(broadphase.AddProxy(10U, MakeBox(0.0F, 0.0F, 0.0F, 2.0F, 2.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(4U, MakeBox(2.0F, 0.0F, 0.0F, 4.0F, 2.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(9U, MakeBox(2.5F, 0.0F, 0.0F, 5.0F, 2.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(2U, MakeBox(0.0F, 2.0F, 0.0F, 2.0F, 4.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(7U, MakeBox(0.5F, 0.5F, 2.5F, 1.5F, 1.5F, 4.0F)));

    std::vector<PairKey> pairs;
    broadphase.ComputePairs(pairs);
    // 10 overlaps 4 and 2 by touching faces; 4 overlaps 9 by volume and 2 at an
    // edge; 7 is separated in Z from every other proxy.
    const std::vector<PairKey> expected{{2U, 4U}, {2U, 10U}, {4U, 9U}, {4U, 10U}};
    REQUIRE(pairs == expected);

    // Calling ComputePairs again is stable and clears the previous output.
    broadphase.ComputePairs(pairs);
    REQUIRE(pairs == expected);
}

TEST_CASE("3D broadphase matches brute-force oracle for random AABBs", "[collision][broadphase3]") {
    DeterministicRng rng(0x3D3D5EED1234ULL);
    for (int round = 0; round < 20; ++round) {
        Broadphase3 broadphase;
        std::vector<std::pair<std::uint32_t, AABB3>> proxies;
        const std::uint32_t count = 10U + static_cast<std::uint32_t>(round % 7) * 8U;
        for (std::uint32_t i = 0U; i < count; ++i) {
            const Real cx = static_cast<Real>(rng.NextUnitDouble() * 20.0 - 10.0);
            const Real cy = static_cast<Real>(rng.NextUnitDouble() * 20.0 - 10.0);
            const Real cz = static_cast<Real>(rng.NextUnitDouble() * 20.0 - 10.0);
            const Real hx = static_cast<Real>(rng.NextUnitDouble() * 2.0 + 0.1);
            const Real hy = static_cast<Real>(rng.NextUnitDouble() * 2.0 + 0.1);
            const Real hz = static_cast<Real>(rng.NextUnitDouble() * 2.0 + 0.1);
            const std::uint32_t id = round % 2 == 0 ? i * 3U + 1U : (count - i) * 5U + 2U;
            const AABB3 aabb = MakeBox(cx - hx, cy - hy, cz - hz, cx + hx, cy + hy, cz + hz);
            REQUIRE(broadphase.AddProxy(id, aabb));
            proxies.emplace_back(id, aabb);
        }

        std::vector<PairKey> pairs;
        broadphase.ComputePairs(pairs);
        REQUIRE(pairs == BruteForceOracle(proxies));

        // Updating and removing proxies must keep matching the oracle.
        for (std::uint32_t removed = 0U; removed < count / 3U; ++removed) {
            const std::uint32_t id = proxies.back().first;
            REQUIRE(broadphase.RemoveProxy(id));
            proxies.pop_back();
        }
        if (!proxies.empty()) {
            const std::uint32_t id = proxies.front().first;
            const AABB3 moved = MakeBox(-1.0F, -1.0F, -1.0F, 1.0F, 1.0F, 1.0F);
            REQUIRE(broadphase.UpdateProxy(id, moved));
            proxies.front().second = moved;
        }
        broadphase.ComputePairs(pairs);
        REQUIRE(pairs == BruteForceOracle(proxies));
    }
}
