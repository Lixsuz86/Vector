#include <catch2/catch_test_macros.hpp>

#include "deterministic_rng.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <vectors/collision/broadphase.hpp>
#include <vectors/math/aabb2.hpp>
#include <vectors/math/real.hpp>

namespace {

using vectors::AABB2;
using vectors::Broadphase;
using vectors::PairKey;
using vectors::Real;
using vectors::Vec2;
using vectors::examples::DeterministicRng;

[[nodiscard]] AABB2 MakeAabb(Real minX, Real minY, Real maxX, Real maxY) {
    return AABB2{Vec2{minX, minY}, Vec2{maxX, maxY}};
}

[[nodiscard]] std::vector<PairKey>
BruteForceOracle(const std::vector<std::pair<std::uint32_t, AABB2>>& proxies) {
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

TEST_CASE("broadphase validates proxy operations", "[collision][broadphase]") {
    Broadphase broadphase;
    broadphase.Reserve(4U);
    REQUIRE(broadphase.ProxyCount() == 0U);

    const AABB2 valid = MakeAabb(-1.0F, -1.0F, 1.0F, 1.0F);
    REQUIRE(broadphase.AddProxy(7U, valid));
    REQUIRE(broadphase.ContainsProxy(7U));
    REQUIRE(broadphase.ProxyCount() == 1U);
    REQUIRE_FALSE(broadphase.AddProxy(7U, valid));

    REQUIRE_FALSE(broadphase.AddProxy(8U, MakeAabb(2.0F, 0.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.AddProxy(
        8U, MakeAabb(std::numeric_limits<Real>::quiet_NaN(), 0.0F, 1.0F, 1.0F)));
    REQUIRE_FALSE(broadphase.UpdateProxy(99U, valid));
    REQUIRE_FALSE(broadphase.UpdateProxy(7U, MakeAabb(0.0F, 2.0F, 1.0F, 1.0F)));
    REQUIRE(broadphase.UpdateProxy(7U, MakeAabb(0.0F, 0.0F, 2.0F, 2.0F)));
    REQUIRE_FALSE(broadphase.RemoveProxy(99U));
    REQUIRE(broadphase.RemoveProxy(7U));
    REQUIRE_FALSE(broadphase.ContainsProxy(7U));
    REQUIRE(broadphase.ProxyCount() == 0U);

    REQUIRE(broadphase.AddProxy(1U, valid));
    broadphase.Clear();
    REQUIRE(broadphase.ProxyCount() == 0U);
}

TEST_CASE("broadphase emits canonical touching pairs once", "[collision][broadphase]") {
    Broadphase broadphase;
    REQUIRE(broadphase.AddProxy(10U, MakeAabb(0.0F, 0.0F, 2.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(4U, MakeAabb(2.0F, 0.0F, 4.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(9U, MakeAabb(2.5F, 0.0F, 5.0F, 2.0F)));
    REQUIRE(broadphase.AddProxy(2U, MakeAabb(0.0F, 2.0F, 2.0F, 4.0F)));

    std::vector<PairKey> pairs;
    broadphase.ComputePairs(pairs);
    const std::vector<PairKey> expected = {
        PairKey{2U, 4U},
        PairKey{2U, 10U},
        PairKey{4U, 9U},
        PairKey{4U, 10U},
    };
    REQUIRE(pairs == expected);

    std::vector<PairKey> firstOrder;
    std::vector<PairKey> secondOrder;
    broadphase.ComputePairs(firstOrder);
    broadphase.ComputePairs(secondOrder);
    REQUIRE(firstOrder == secondOrder);
}

TEST_CASE("broadphase matches brute-force oracle on randomized scenes", "[collision][broadphase]") {
    DeterministicRng rng(0xC0111D1202ULL);
    for (int scene = 0; scene < 40; ++scene) {
        const std::size_t count = 12U + rng.NextBelow(24U);
        std::vector<std::pair<std::uint32_t, AABB2>> proxies;
        proxies.reserve(count);
        Broadphase broadphase;
        broadphase.Reserve(count);

        for (std::size_t i = 0U; i < count; ++i) {
            const Real centerX = static_cast<Real>(rng.NextUnitDouble() * 20.0 - 10.0);
            const Real centerY = static_cast<Real>(rng.NextUnitDouble() * 20.0 - 10.0);
            const Real width = static_cast<Real>(0.2 + rng.NextUnitDouble() * 2.4);
            const Real height = static_cast<Real>(0.2 + rng.NextUnitDouble() * 2.4);
            const std::uint32_t id = static_cast<std::uint32_t>(100U + i * 3U);
            const AABB2 aabb = MakeAabb(centerX - width * 0.5F, centerY - height * 0.5F,
                                        centerX + width * 0.5F, centerY + height * 0.5F);
            proxies.push_back({id, aabb});
            REQUIRE(broadphase.AddProxy(id, aabb));
        }

        std::vector<PairKey> actual;
        broadphase.ComputePairs(actual);
        const std::vector<PairKey> expected = BruteForceOracle(proxies);
        REQUIRE(actual == expected);

        if (!proxies.empty()) {
            REQUIRE(broadphase.RemoveProxy(proxies[0].first));
            proxies.erase(proxies.begin());
            broadphase.ComputePairs(actual);
            REQUIRE(actual == BruteForceOracle(proxies));
        }
    }
}
