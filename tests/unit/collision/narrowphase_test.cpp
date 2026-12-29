#include <catch2/catch_test_macros.hpp>

#include "deterministic_rng.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <vectors/collision/narrowphase.hpp>
#include <vectors/collision/shapes.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>

#include "near.hpp"

namespace {

using vectors::Collide;
using vectors::ContactManifold;
using vectors::FeatureIndexOf;
using vectors::FeatureKindOf;
using vectors::kAngleTolerance;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPositionTolerance;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::examples::DeterministicRng;
using vectors::tests::Near;

[[nodiscard]] bool NearVec(const Vec2& actual, const Vec2& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance);
}

[[nodiscard]] bool IsFiniteManifold(const ContactManifold& manifold) {
    if (!std::isfinite(manifold.normal.x) || !std::isfinite(manifold.normal.y)) {
        return false;
    }
    if (manifold.pointCount > 2U) {
        return false;
    }
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        const auto& point = manifold.points[i];
        if (!std::isfinite(point.position.x) || !std::isfinite(point.position.y) ||
            !std::isfinite(point.penetration) || point.penetration < 0.0F) {
            return false;
        }
    }
    return true;
}

struct ShapeCase {
    Shape shape;
    Transform2 transform;
};

[[nodiscard]] ShapeCase MakeRandomShape(DeterministicRng& rng) {
    const std::uint64_t kind = rng.NextBelow(3U);
    const Real px = static_cast<Real>(rng.NextUnitDouble() * 8.0 - 4.0);
    const Real py = static_cast<Real>(rng.NextUnitDouble() * 8.0 - 4.0);
    const Real angle = static_cast<Real>(rng.NextUnitDouble() * 6.2831853 - 3.1415926);
    const Transform2 transform{Rot2::FromAngle(angle), Vec2{px, py}};

    if (kind == 0U) {
        const Real radius = static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.5);
        const auto result = MakeCircle(radius);
        REQUIRE(result.Ok());
        return ShapeCase{result.shape, transform};
    }
    if (kind == 1U) {
        const auto result = MakeBox(static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.2),
                                    static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.2));
        REQUIRE(result.Ok());
        return ShapeCase{result.shape, transform};
    }

    const std::uint64_t countChoice = rng.NextBelow(3U);
    const std::size_t count = countChoice == 0U ? 3U : (countChoice == 1U ? 5U : 6U);
    std::array<Vec2, 6> vertices{};
    const Real radius = static_cast<Real>(0.5 + rng.NextUnitDouble() * 1.0);
    for (std::size_t i = 0U; i < count; ++i) {
        const Real theta = 6.2831853F * static_cast<Real>(i) / static_cast<Real>(count);
        vertices[i] = Vec2{radius * std::cos(theta), radius * std::sin(theta)};
    }
    const auto result = MakePolygon({vertices.data(), count});
    REQUIRE(result.Ok());
    return ShapeCase{result.shape, transform};
}

} // namespace

TEST_CASE("circle-circle contact matches analytic values", "[collision][narrowphase]") {
    const auto circle = MakeCircle(1.0F);
    REQUIRE(circle.Ok());

    const ContactManifold overlap = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                            circle.shape, Transform2{Rot2{}, Vec2{1.5F, 0.0F}});
    REQUIRE(overlap.IsTouching());
    REQUIRE(overlap.pointCount == 1U);
    REQUIRE(NearVec(overlap.normal, Vec2{1.0F, 0.0F}, kMathTolerance));
    REQUIRE(Near(overlap.points[0].penetration, 0.5F, kPositionTolerance));
    REQUIRE(Near(overlap.points[0].position.x, 0.75F, kPositionTolerance));
    REQUIRE(Near(overlap.points[0].position.y, 0.0F, kPositionTolerance));
    REQUIRE(IsFiniteManifold(overlap));

    const ContactManifold touching = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                             circle.shape, Transform2{Rot2{}, Vec2{2.0F, 0.0F}});
    REQUIRE(touching.IsTouching());
    REQUIRE(Near(touching.points[0].penetration, 0.0F, kPositionTolerance));
    REQUIRE(Near(touching.points[0].position.x, 1.0F, kPositionTolerance));

    const ContactManifold separated = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                              circle.shape, Transform2{Rot2{}, Vec2{2.5F, 0.0F}});
    REQUIRE_FALSE(separated.IsTouching());
    REQUIRE(separated.pointCount == 0U);

    const ContactManifold concentric =
        Collide(circle.shape, Transform2{}, circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}});
    REQUIRE(concentric.IsTouching());
    REQUIRE(Near(concentric.points[0].penetration, 2.0F, kPositionTolerance));
    REQUIRE(IsFiniteManifold(concentric));
}

TEST_CASE("circle-polygon face and vertex contacts match analytic geometry",
          "[collision][narrowphase]") {
    const auto circle = MakeCircle(1.5F);
    const auto box = MakeBox(1.0F, 1.0F);
    REQUIRE(circle.Ok());
    REQUIRE(box.Ok());

    const ContactManifold face = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                         box.shape, Transform2{Rot2{}, Vec2{2.0F, 0.0F}});
    REQUIRE(face.IsTouching());
    REQUIRE(face.pointCount == 1U);
    REQUIRE(NearVec(face.normal, Vec2{1.0F, 0.0F}, kMathTolerance));
    REQUIRE(Near(face.points[0].penetration, 0.5F, kPositionTolerance));
    REQUIRE(Near(face.points[0].position.x, 1.25F, kPositionTolerance));
    REQUIRE(FeatureKindOf(face.points[0].featureId) == vectors::FeatureKind::Edge);

    const ContactManifold vertex = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                           box.shape, Transform2{Rot2{}, Vec2{2.0F, 2.0F}});
    REQUIRE(vertex.IsTouching());
    REQUIRE(vertex.pointCount == 1U);
    const Vec2 expectedNormal = Vec2{1.0F, 1.0F}.NormalizedOrZero();
    REQUIRE(NearVec(vertex.normal, expectedNormal, kMathTolerance));
    REQUIRE(Near(vertex.points[0].penetration, 1.5F - std::sqrt(2.0F), kPositionTolerance));
    REQUIRE(FeatureKindOf(vertex.points[0].featureId) == vectors::FeatureKind::Vertex);

    const ContactManifold separated = Collide(circle.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                              box.shape, Transform2{Rot2{}, Vec2{5.0F, 0.0F}});
    REQUIRE_FALSE(separated.IsTouching());
}

TEST_CASE("circle deep containment inside polygon has positive depth", "[collision][narrowphase]") {
    const auto circle = MakeCircle(0.5F);
    const auto box = MakeBox(4.0F, 4.0F);
    REQUIRE(circle.Ok());
    REQUIRE(box.Ok());

    const ContactManifold inside = Collide(circle.shape, Transform2{Rot2{}, Vec2{2.0F, 2.0F}},
                                           box.shape, Transform2{Rot2{}, Vec2{5.0F, 5.0F}});
    REQUIRE(inside.IsTouching());
    REQUIRE(inside.pointCount == 1U);
    REQUIRE(Near(inside.points[0].penetration, 1.5F, kPositionTolerance));
    REQUIRE(NearVec(inside.normal, Vec2{0.0F, 1.0F}, kMathTolerance));
    REQUIRE(IsFiniteManifold(inside));
}

TEST_CASE("box-box face contact emits two ordered points", "[collision][narrowphase]") {
    const auto box = MakeBox(1.0F, 1.0F);
    REQUIRE(box.Ok());

    const ContactManifold manifold = Collide(box.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                             box.shape, Transform2{Rot2{}, Vec2{0.0F, 1.5F}});
    REQUIRE(manifold.IsTouching());
    REQUIRE(manifold.pointCount == 2U);
    REQUIRE(NearVec(manifold.normal, Vec2{0.0F, 1.0F}, kMathTolerance));
    REQUIRE(Near(manifold.points[0].penetration, 0.5F, kPositionTolerance));
    REQUIRE(Near(manifold.points[1].penetration, 0.5F, kPositionTolerance));
    REQUIRE(Near(manifold.points[0].position.x, -1.0F, kPositionTolerance));
    REQUIRE(Near(manifold.points[1].position.x, 1.0F, kPositionTolerance));
    REQUIRE(Near(manifold.points[0].position.y, 0.75F, kPositionTolerance));
    REQUIRE(Near(manifold.points[1].position.y, 0.75F, kPositionTolerance));
    REQUIRE(manifold.points[0].featureId != manifold.points[1].featureId);

    const ContactManifold separated = Collide(box.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                              box.shape, Transform2{Rot2{}, Vec2{0.0F, 2.5F}});
    REQUIRE_FALSE(separated.IsTouching());
}

TEST_CASE("rotated polygon contact is finite and flip-symmetric", "[collision][narrowphase]") {
    const auto box = MakeBox(1.5F, 0.8F);
    REQUIRE(box.Ok());
    const Transform2 transformA{Rot2::FromAngle(0.3F), Vec2{0.0F, 0.0F}};
    const Transform2 transformB{Rot2::FromAngle(1.1F), Vec2{1.2F, 0.7F}};

    const ContactManifold forward = Collide(box.shape, transformA, box.shape, transformB);
    const ContactManifold reverse = Collide(box.shape, transformB, box.shape, transformA);
    REQUIRE(forward.IsTouching());
    REQUIRE(reverse.IsTouching());
    REQUIRE(IsFiniteManifold(forward));
    REQUIRE(forward.pointCount == reverse.pointCount);
    REQUIRE(NearVec(forward.normal, -reverse.normal, kMathTolerance));
    for (std::uint8_t i = 0U; i < forward.pointCount; ++i) {
        REQUIRE(
            NearVec(forward.points[i].position, reverse.points[i].position, kPositionTolerance));
        REQUIRE(
            Near(forward.points[i].penetration, reverse.points[i].penetration, kPositionTolerance));
        REQUIRE(forward.points[i].featureId == reverse.points[i].featureId);
    }
}

TEST_CASE("deep polygon containment reports nonzero depth and unit normal",
          "[collision][narrowphase]") {
    const auto outer = MakeBox(3.0F, 3.0F);
    const auto inner = MakeBox(1.0F, 1.0F);
    REQUIRE(outer.Ok());
    REQUIRE(inner.Ok());

    const ContactManifold manifold = Collide(outer.shape, Transform2{Rot2{}, Vec2{0.0F, 0.0F}},
                                             inner.shape, Transform2{Rot2{}, Vec2{0.5F, 0.2F}});
    REQUIRE(manifold.IsTouching());
    REQUIRE(manifold.pointCount == 2U);
    REQUIRE(NearVec(manifold.normal, Vec2{1.0F, 0.0F}, kMathTolerance));
    REQUIRE(Near(manifold.points[0].penetration, 3.5F, kPositionTolerance));
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        REQUIRE(manifold.points[i].penetration > 0.0F);
    }
}

TEST_CASE("randomized shape pairs satisfy flip symmetry and finiteness",
          "[collision][narrowphase]") {
    DeterministicRng rng(0xFA11F11B02ULL);
    for (int iteration = 0; iteration < 500; ++iteration) {
        const ShapeCase a = MakeRandomShape(rng);
        const ShapeCase b = MakeRandomShape(rng);
        const ContactManifold forward = Collide(a.shape, a.transform, b.shape, b.transform);
        const ContactManifold reverse = Collide(b.shape, b.transform, a.shape, a.transform);
        REQUIRE(IsFiniteManifold(forward));
        REQUIRE(IsFiniteManifold(reverse));
        REQUIRE(forward.IsTouching() == reverse.IsTouching());
        if (forward.IsTouching()) {
            REQUIRE(NearVec(forward.normal, -reverse.normal, kMathTolerance));
            REQUIRE(forward.pointCount == reverse.pointCount);
            for (std::uint8_t i = 0U; i < forward.pointCount; ++i) {
                REQUIRE(NearVec(forward.points[i].position, reverse.points[i].position,
                                kPositionTolerance));
                REQUIRE(Near(forward.points[i].penetration, reverse.points[i].penetration,
                             kPositionTolerance));
                REQUIRE(forward.points[i].featureId == reverse.points[i].featureId);
                REQUIRE(FeatureIndexOf(forward.points[i].featureId) < 0x3FFFFFFFU);
            }
        }
    }
}

TEST_CASE("invalid shapes and non-finite transforms produce empty manifolds",
          "[collision][narrowphase]") {
    const auto circle = MakeCircle(1.0F);
    REQUIRE(circle.Ok());
    const Shape invalid{};
    REQUIRE_FALSE(Collide(invalid, Transform2{}, circle.shape, Transform2{}).IsTouching());
    REQUIRE_FALSE(Collide(circle.shape, Transform2{}, invalid, Transform2{}).IsTouching());
    const Transform2 nonFinite{Rot2::FromAngle(kHalfPi),
                               Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}};
    REQUIRE_FALSE(Collide(circle.shape, nonFinite, circle.shape, Transform2{}).IsTouching());
}
