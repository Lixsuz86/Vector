#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <type_traits>

#include <vectors/core/ids.hpp>

namespace {

using vectors::BodyId;
using vectors::BodyTag;
using vectors::Handle;
using vectors::HandlePool;
using vectors::ShapeId;
using vectors::ShapeTag;

static_assert(!std::is_same_v<BodyId, ShapeId>, "BodyId and ShapeId must be distinct types");
static_assert(std::is_same_v<BodyId, Handle<BodyTag>>, "BodyId must use BodyTag");
static_assert(std::is_same_v<ShapeId, Handle<ShapeTag>>, "ShapeId must use ShapeTag");
static_assert(sizeof(BodyId) == 2U * sizeof(std::uint32_t),
              "Handle must pack index and generation");
static_assert(sizeof(ShapeId) == sizeof(BodyId), "ShapeId and BodyId must have the same layout");
static_assert(std::is_trivially_copyable_v<BodyId>, "Handle must stay a value type");

} // namespace

TEST_CASE("Handle default construction is invalid", "[core][handle]") {
    const BodyId handle;
    REQUIRE_FALSE(handle.IsValid());
    REQUIRE(handle.Index() == BodyId::kInvalidIndex);
    REQUIRE(handle.Generation() == BodyId::kInvalidGeneration);
    REQUIRE(handle == BodyId::Invalid());

    REQUIRE_FALSE(BodyId::FromParts(0U, BodyId::kInvalidGeneration).IsValid());
    REQUIRE_FALSE(BodyId::FromParts(BodyId::kInvalidIndex, 1U).IsValid());

    HandlePool<BodyTag> pool;
    REQUIRE_FALSE(pool.IsAlive(handle));
    REQUIRE_FALSE(pool.Release(handle));
    REQUIRE(pool.SlotCount() == 0U);
}

TEST_CASE("Handle pool reuses slots with a new generation and rejects stale handles",
          "[core][handle]") {
    HandlePool<BodyTag> pool;
    pool.Reserve(4U);

    const BodyId first = pool.Acquire();
    REQUIRE(first.IsValid());
    REQUIRE(pool.IsAlive(first));
    REQUIRE(pool.SlotCount() == 1U);

    const std::uint32_t firstIndex = first.Index();
    const std::uint32_t firstGeneration = first.Generation();

    REQUIRE(pool.Release(first));
    REQUIRE_FALSE(pool.IsAlive(first));
    REQUIRE(pool.SlotCount() == 1U);

    const BodyId second = pool.Acquire();
    REQUIRE(second.IsValid());
    REQUIRE(pool.IsAlive(second));
    REQUIRE(second.Index() == firstIndex);
    REQUIRE(second.Generation() != firstGeneration);
    REQUIRE(pool.SlotCount() == 1U);

    // A stale handle must not be able to release the live handle that reused its slot.
    REQUIRE_FALSE(pool.IsAlive(first));
    REQUIRE_FALSE(pool.Release(first));
    REQUIRE(pool.IsAlive(second));

    const BodyId staleSecond = second;
    REQUIRE(pool.Release(second));
    REQUIRE_FALSE(pool.IsAlive(staleSecond));

    const BodyId third = pool.Acquire();
    REQUIRE(third.Index() == firstIndex);
    REQUIRE(third.Generation() != staleSecond.Generation());
    REQUIRE(pool.IsAlive(third));
    REQUIRE_FALSE(pool.IsAlive(staleSecond));
    REQUIRE_FALSE(pool.Release(staleSecond));
    REQUIRE(pool.IsAlive(third));
    REQUIRE(pool.SlotCount() == 1U);
}

TEST_CASE("Handle pool serves distinct slots before recycling free slots", "[core][handle]") {
    HandlePool<BodyTag> pool;

    const BodyId first = pool.Acquire();
    const BodyId second = pool.Acquire();
    REQUIRE(first.IsValid());
    REQUIRE(second.IsValid());
    REQUIRE(first.Index() != second.Index());
    REQUIRE(pool.SlotCount() == 2U);

    REQUIRE(pool.Release(first));
    const BodyId reused = pool.Acquire();
    REQUIRE(reused.Index() == first.Index());
    REQUIRE(reused.Generation() != first.Generation());
    REQUIRE(pool.IsAlive(reused));
    REQUIRE(pool.IsAlive(second));
    REQUIRE_FALSE(pool.IsAlive(first));
    REQUIRE(pool.SlotCount() == 2U);
}

TEST_CASE("Handle ordering is deterministic and typed pools are independent", "[core][handle]") {
    HandlePool<BodyTag> bodies;
    HandlePool<ShapeTag> shapes;

    const BodyId body = bodies.Acquire();
    const ShapeId shape = shapes.Acquire();

    REQUIRE(body.IsValid());
    REQUIRE(shape.IsValid());
    REQUIRE(bodies.IsAlive(body));
    REQUIRE(shapes.IsAlive(shape));
    REQUIRE(body.Index() == shape.Index());

    const BodyId lower = BodyId::FromParts(0U, 1U);
    const BodyId higher = BodyId::FromParts(0U, 2U);
    REQUIRE(lower < higher);
    REQUIRE(higher > lower);
    REQUIRE(lower != higher);
    REQUIRE(lower.Value() == (std::uint64_t{1U} << 32U));
    REQUIRE(higher.Value() == (std::uint64_t{2U} << 32U));
}
