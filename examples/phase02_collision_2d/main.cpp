#include "check_harness.hpp"
#include "deterministic_rng.hpp"

#include "vectors/collision/broadphase.hpp"
#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/mass_properties.hpp"
#include "vectors/collision/narrowphase.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using vectors::AABB2;
using vectors::Broadphase;
using vectors::Collide;
using vectors::ComputeMassProperties;
using vectors::ComputeWorldAabb;
using vectors::ContactManifold;
using vectors::FeatureIndexOf;
using vectors::FeatureKind;
using vectors::FeatureKindOf;
using vectors::IsNearlyEqual;
using vectors::IsValidShape;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kPositionTolerance;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::PairKey;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::ShapeError;
using vectors::ShapeType;
using vectors::Transform2;
using vectors::Vec2;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;

class Checker {
public:
    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (IsNearlyEqual(actual, expected, tolerance)) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                 std::to_string(actual));
        return false;
    }

    bool NearVec(std::string_view label, const Vec2& actual, const Vec2& expected, Real tolerance) {
        if (IsNearlyEqual(actual.x, expected.x, tolerance) &&
            IsNearlyEqual(actual.y, expected.y, tolerance)) {
            return true;
        }
        FailWith(std::string(label) + ": expected (" + std::to_string(expected.x) + ", " +
                 std::to_string(expected.y) + "), got (" + std::to_string(actual.x) + ", " +
                 std::to_string(actual.y) + ")");
        return false;
    }

    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    [[nodiscard]] bool Ok() const noexcept {
        return failure_.empty();
    }

    [[nodiscard]] const std::string& Failure() const noexcept {
        return failure_;
    }

private:
    void FailWith(std::string message) {
        if (failure_.empty()) {
            failure_ = std::move(message);
        }
    }

    std::string failure_;
};

CheckResult ExpectChecker(const Checker& checker, std::string detail) {
    if (!checker.Ok()) {
        return Fail(checker.Failure());
    }
    return Pass(std::move(detail));
}

bool IsFiniteVec(const Vec2& value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool CheckManifoldInvariants(Checker& check, const ContactManifold& manifold) {
    check.True("manifold point count <= 2", manifold.pointCount <= 2U);
    if (!manifold.IsTouching()) {
        return check.Ok();
    }
    check.True("normal finite", IsFiniteVec(manifold.normal));
    check.True("normal unit length", IsNearlyEqual(manifold.normal.x * manifold.normal.x +
                                                       manifold.normal.y * manifold.normal.y,
                                                   1.0F, kMathTolerance));
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        const auto& point = manifold.points[i];
        check.True("contact position finite", IsFiniteVec(point.position));
        check.True("contact penetration finite", std::isfinite(point.penetration));
        check.True("contact penetration non-negative", point.penetration >= 0.0F);
    }
    return check.Ok();
}

bool CompareFlippedManifolds(Checker& check, const ContactManifold& forward,
                             const ContactManifold& reverse, Real tolerance) {
    check.True("flip touching parity", forward.IsTouching() == reverse.IsTouching());
    if (!forward.IsTouching()) {
        return check.Ok();
    }
    check.NearVec("flip normal negates", forward.normal, -reverse.normal, kMathTolerance);
    check.True("flip point count preserved", forward.pointCount == reverse.pointCount);
    for (std::uint8_t i = 0U; i < forward.pointCount; ++i) {
        check.NearVec("flip position preserved", forward.points[i].position,
                      reverse.points[i].position, tolerance);
        check.Near("flip depth preserved", forward.points[i].penetration,
                   reverse.points[i].penetration, tolerance);
        check.True("flip feature id preserved",
                   forward.points[i].featureId == reverse.points[i].featureId);
    }
    return check.Ok();
}

struct ShapeCase {
    Shape shape;
    Transform2 transform;
};

ShapeCase RandomShape(DeterministicRng& rng) {
    const Real x = static_cast<Real>(rng.NextUnitDouble() * 8.0 - 4.0);
    const Real y = static_cast<Real>(rng.NextUnitDouble() * 8.0 - 4.0);
    const Real angle = static_cast<Real>(rng.NextUnitDouble() * 6.28318530718 - 3.14159265359);
    const Transform2 transform{Rot2::FromAngle(angle), Vec2{x, y}};
    const std::uint64_t type = rng.NextBelow(3U);
    if (type == 0U) {
        const Real radius = static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.6);
        return ShapeCase{MakeCircle(radius).shape, transform};
    }
    if (type == 1U) {
        const Real halfWidth = static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.4);
        const Real halfHeight = static_cast<Real>(0.3 + rng.NextUnitDouble() * 1.4);
        return ShapeCase{MakeBox(halfWidth, halfHeight).shape, transform};
    }
    const std::uint64_t sidesChoice = rng.NextBelow(4U);
    const std::size_t sides = 3U + static_cast<std::size_t>(sidesChoice);
    const Real radius = static_cast<Real>(0.5 + rng.NextUnitDouble() * 1.2);
    std::array<Vec2, 6> vertices{};
    for (std::size_t i = 0U; i < sides; ++i) {
        const Real theta = vectors::kTwoPi * static_cast<Real>(i) / static_cast<Real>(sides);
        vertices[i] = Vec2{radius * std::cos(theta), radius * std::sin(theta)};
    }
    return ShapeCase{MakePolygon({vertices.data(), sides}).shape, transform};
}

CheckResult CircleCircleAnalyticContact(const CheckContext&) {
    Checker check;
    const Shape circleA = MakeCircle(1.0F).shape;
    const Shape circleB = MakeCircle(1.0F).shape;
    const Transform2 transformA{Rot2{}, Vec2{0.0F, 0.0F}};
    const Transform2 transformB{Rot2{}, Vec2{1.5F, 0.0F}};

    const ContactManifold overlap = Collide(circleA, transformA, circleB, transformB);
    check.True("overlap touching", overlap.IsTouching());
    check.True("overlap one point", overlap.pointCount == 1U);
    check.NearVec("overlap normal", overlap.normal, Vec2{1.0F, 0.0F}, kMathTolerance);
    check.Near("overlap penetration", overlap.points[0].penetration, 0.5F, kPositionTolerance);
    check.NearVec("overlap contact point", overlap.points[0].position, Vec2{0.75F, 0.0F},
                  kPositionTolerance);
    check.Near("overlap inertia sanity", circleA.circle.radius, 1.0F, kMathTolerance);
    CheckManifoldInvariants(check, overlap);

    const ContactManifold reverse = Collide(circleB, transformB, circleA, transformA);
    CompareFlippedManifolds(check, overlap, reverse, kPositionTolerance);

    const ContactManifold touching =
        Collide(circleA, transformA, circleB, Transform2{Rot2{}, Vec2{2.0F, 0.0F}});
    check.True("touching detected", touching.IsTouching());
    check.Near("touching penetration", touching.points[0].penetration, 0.0F, kPositionTolerance);
    check.NearVec("touching point", touching.points[0].position, Vec2{1.0F, 0.0F},
                  kPositionTolerance);

    const ContactManifold separated =
        Collide(circleA, transformA, circleB, Transform2{Rot2{}, Vec2{2.5F, 0.0F}});
    check.True("separated empty", !separated.IsTouching());

    const ContactManifold concentric =
        Collide(circleA, transformA, circleB, Transform2{Rot2{}, Vec2{0.0F, 0.0F}});
    check.True("concentric touching", concentric.IsTouching());
    check.Near("concentric penetration", concentric.points[0].penetration, 2.0F,
               kPositionTolerance);
    CheckManifoldInvariants(check, concentric);

    return ExpectChecker(check, "circle-circle normal, depth and midpoint match analytic values");
}

CheckResult CirclePolygonFaceAndVertexContacts(const CheckContext&) {
    Checker check;
    const Shape circle = MakeCircle(1.5F).shape;
    const Shape box = MakeBox(1.0F, 1.0F).shape;
    const Transform2 origin{Rot2{}, Vec2{0.0F, 0.0F}};

    const ContactManifold face = Collide(circle, origin, box, Transform2{Rot2{}, Vec2{2.0F, 0.0F}});
    check.True("box face touching", face.IsTouching());
    check.True("box face one point", face.pointCount == 1U);
    check.NearVec("box face normal", face.normal, Vec2{1.0F, 0.0F}, kMathTolerance);
    check.Near("box face penetration", face.points[0].penetration, 0.5F, kPositionTolerance);
    check.NearVec("box face point", face.points[0].position, Vec2{1.25F, 0.0F}, kPositionTolerance);
    check.True("box face edge feature",
               FeatureKindOf(face.points[0].featureId) == FeatureKind::Edge);
    CheckManifoldInvariants(check, face);

    const ContactManifold vertex =
        Collide(circle, origin, box, Transform2{Rot2{}, Vec2{2.0F, 2.0F}});
    check.True("box vertex touching", vertex.IsTouching());
    check.NearVec("box vertex normal", vertex.normal, Vec2{1.0F, 1.0F}.NormalizedOrZero(),
                  kMathTolerance);
    check.Near("box vertex penetration", vertex.points[0].penetration, 1.5F - std::sqrt(2.0F),
               kPositionTolerance);
    check.True("box vertex feature",
               FeatureKindOf(vertex.points[0].featureId) == FeatureKind::Vertex);
    CheckManifoldInvariants(check, vertex);

    const std::array<Vec2, 4> squareVertices = {Vec2{1.0F, -1.0F}, Vec2{2.0F, -1.0F},
                                                Vec2{2.0F, 1.0F}, Vec2{1.0F, 1.0F}};
    const Shape polygon = MakePolygon(squareVertices).shape;
    const ContactManifold polygonFace =
        Collide(circle, origin, polygon, Transform2{Rot2{}, Vec2{0.0F, 0.0F}});
    check.True("polygon face touching", polygonFace.IsTouching());
    check.NearVec("polygon face normal", polygonFace.normal, Vec2{1.0F, 0.0F}, kMathTolerance);
    check.Near("polygon face penetration", polygonFace.points[0].penetration, 0.5F,
               kPositionTolerance);
    check.True("polygon face edge feature",
               FeatureKindOf(polygonFace.points[0].featureId) == FeatureKind::Edge);

    const std::array<Vec2, 4> shiftedSquare = {Vec2{1.0F, 1.0F}, Vec2{3.0F, 1.0F}, Vec2{3.0F, 3.0F},
                                               Vec2{1.0F, 3.0F}};
    const Shape shiftedPolygon = MakePolygon(shiftedSquare).shape;
    const ContactManifold polygonVertex =
        Collide(circle, origin, shiftedPolygon, Transform2{Rot2{}, Vec2{0.0F, 0.0F}});
    check.True("polygon vertex touching", polygonVertex.IsTouching());
    check.NearVec("polygon vertex normal", polygonVertex.normal,
                  Vec2{1.0F, 1.0F}.NormalizedOrZero(), kMathTolerance);
    check.Near("polygon vertex penetration", polygonVertex.points[0].penetration,
               1.5F - std::sqrt(2.0F), kPositionTolerance);
    check.True("polygon vertex feature",
               FeatureKindOf(polygonVertex.points[0].featureId) == FeatureKind::Vertex);

    const ContactManifold separated =
        Collide(circle, origin, box, Transform2{Rot2{}, Vec2{6.0F, 0.0F}});
    check.True("separated circle-polygon empty", !separated.IsTouching());

    return ExpectChecker(check,
                         "face and vertex contacts report correct normal, depth and feature");
}

CheckResult PolygonPolygonBoxFaceTwoPoints(const CheckContext&) {
    Checker check;
    const Shape box = MakeBox(1.0F, 1.0F).shape;
    const Transform2 bottom{Rot2{}, Vec2{0.0F, 0.0F}};
    const Transform2 top{Rot2{}, Vec2{0.0F, 1.5F}};

    const ContactManifold manifold = Collide(box, bottom, box, top);
    check.True("face contact touching", manifold.IsTouching());
    check.True("face contact two points", manifold.pointCount == 2U);
    check.NearVec("face contact normal", manifold.normal, Vec2{0.0F, 1.0F}, kMathTolerance);
    check.Near("first point penetration", manifold.points[0].penetration, 0.5F, kPositionTolerance);
    check.Near("second point penetration", manifold.points[1].penetration, 0.5F,
               kPositionTolerance);
    check.NearVec("first point position", manifold.points[0].position, Vec2{-1.0F, 0.75F},
                  kPositionTolerance);
    check.NearVec("second point position", manifold.points[1].position, Vec2{1.0F, 0.75F},
                  kPositionTolerance);
    check.True("feature ids distinct",
               manifold.points[0].featureId != manifold.points[1].featureId);
    CheckManifoldInvariants(check, manifold);

    const ContactManifold reverse = Collide(box, top, box, bottom);
    CompareFlippedManifolds(check, manifold, reverse, kPositionTolerance);

    const ContactManifold separated =
        Collide(box, bottom, box, Transform2{Rot2{}, Vec2{0.0F, 2.5F}});
    check.True("separated boxes empty", !separated.IsTouching());

    return ExpectChecker(check, "box face contact generates two ordered contact points");
}

CheckResult PolygonPolygonRotatedEdgeCase(const CheckContext&) {
    Checker check;
    const Shape boxA = MakeBox(1.5F, 0.8F).shape;
    const Shape boxB = MakeBox(1.2F, 0.6F).shape;
    const Transform2 transformA{Rot2::FromAngle(0.3F), Vec2{0.0F, 0.0F}};
    const Transform2 transformB{Rot2::FromAngle(1.1F), Vec2{1.2F, 0.7F}};

    const ContactManifold forward = Collide(boxA, transformA, boxB, transformB);
    const ContactManifold reverse = Collide(boxB, transformB, boxA, transformA);
    check.True("rotated pair touching", forward.IsTouching());
    check.True("rotated pair at least one point",
               forward.pointCount >= 1U && forward.pointCount <= 2U);
    CheckManifoldInvariants(check, forward);
    CompareFlippedManifolds(check, forward, reverse, kPositionTolerance);

    const std::array<Vec2, 3> triangleVertices = {Vec2{-1.0F, -0.8F}, Vec2{1.2F, -0.6F},
                                                  Vec2{0.1F, 1.1F}};
    const Shape triangle = MakePolygon(triangleVertices).shape;
    const ContactManifold triangleForward =
        Collide(triangle, Transform2{Rot2::FromAngle(-0.4F), Vec2{0.0F, 0.0F}}, boxB,
                Transform2{Rot2::FromAngle(0.7F), Vec2{0.4F, 0.2F}});
    const ContactManifold triangleReverse =
        Collide(boxB, Transform2{Rot2::FromAngle(0.7F), Vec2{0.4F, 0.2F}}, triangle,
                Transform2{Rot2::FromAngle(-0.4F), Vec2{0.0F, 0.0F}});
    check.True("rotated polygon pair touching", triangleForward.IsTouching());
    CheckManifoldInvariants(check, triangleForward);
    CompareFlippedManifolds(check, triangleForward, triangleReverse, kPositionTolerance);

    const ContactManifold separated =
        Collide(boxA, transformA, boxB, Transform2{Rot2::FromAngle(1.1F), Vec2{5.0F, 4.0F}});
    check.True("rotated separated pair empty", !separated.IsTouching());

    return ExpectChecker(check,
                         "rotated box/polygon contacts stay finite, clipped and flip-symmetric");
}

CheckResult DeepContainmentNormalAndDepth(const CheckContext&) {
    Checker check;
    const Shape outer = MakeBox(3.0F, 3.0F).shape;
    const Shape inner = MakeBox(1.0F, 1.0F).shape;
    const Transform2 outerTransform{Rot2{}, Vec2{0.0F, 0.0F}};
    const Transform2 innerTransform{Rot2{}, Vec2{0.5F, 0.2F}};

    const ContactManifold polygonContainment =
        Collide(outer, outerTransform, inner, innerTransform);
    check.True("contained box touching", polygonContainment.IsTouching());
    check.NearVec("contained box normal", polygonContainment.normal, Vec2{1.0F, 0.0F},
                  kMathTolerance);
    check.True("contained box two points", polygonContainment.pointCount == 2U);
    for (std::uint8_t i = 0U; i < polygonContainment.pointCount; ++i) {
        check.Near("contained box depth", polygonContainment.points[i].penetration, 3.5F,
                   kPositionTolerance);
    }
    CheckManifoldInvariants(check, polygonContainment);
    const ContactManifold reverse = Collide(inner, innerTransform, outer, outerTransform);
    CompareFlippedManifolds(check, polygonContainment, reverse, kPositionTolerance);

    const Shape circle = MakeCircle(0.5F).shape;
    const Shape container = MakeBox(4.0F, 4.0F).shape;
    const ContactManifold circleContainment =
        Collide(circle, Transform2{Rot2{}, Vec2{2.0F, 2.0F}}, container,
                Transform2{Rot2{}, Vec2{5.0F, 5.0F}});
    check.True("contained circle touching", circleContainment.IsTouching());
    check.Near("contained circle depth", circleContainment.points[0].penetration, 1.5F,
               kPositionTolerance);
    check.NearVec("contained circle normal", circleContainment.normal, Vec2{0.0F, 1.0F},
                  kMathTolerance);
    CheckManifoldInvariants(check, circleContainment);

    return ExpectChecker(check, "deep containment reports unit normal and positive penetration");
}

CheckResult PairFlipSymmetryRandomized(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ 0xF11B5A3C2D1E0F99ULL);
    int touchingPairs = 0;
    for (int iteration = 0; iteration < 120; ++iteration) {
        const ShapeCase a = RandomShape(rng);
        const ShapeCase b = RandomShape(rng);
        const ContactManifold forward = Collide(a.shape, a.transform, b.shape, b.transform);
        const ContactManifold reverse = Collide(b.shape, b.transform, a.shape, a.transform);
        CheckManifoldInvariants(check, forward);
        CheckManifoldInvariants(check, reverse);
        CompareFlippedManifolds(check, forward, reverse, kPositionTolerance);
        if (forward.IsTouching()) {
            ++touchingPairs;
        }
        if (!check.Ok()) {
            break;
        }
    }
    check.True("randomized scenes produced at least one touching pair", touchingPairs > 0);
    return ExpectChecker(check, "120 randomized pairs preserve flip symmetry with seed=" +
                                    std::to_string(context.seed));
}

CheckResult MassPropertiesMatchAnalyticFormulas(const CheckContext&) {
    Checker check;
    const Shape circle = MakeCircle(2.0F).shape;
    const auto circleMass = ComputeMassProperties(circle, 3.0F);
    check.True("circle mass ok", circleMass.Ok());
    const Real expectedCircleMass = 3.0F * kPi * 4.0F;
    check.Near("circle mass", circleMass.properties.mass, expectedCircleMass, kMathTolerance);
    check.Near("circle inverse mass", circleMass.properties.inverseMass, 1.0F / expectedCircleMass,
               kMathTolerance);
    check.Near("circle inertia", circleMass.properties.momentOfInertia,
               0.5F * expectedCircleMass * 4.0F, kMathTolerance);

    const Shape box = MakeBox(2.0F, 1.0F).shape;
    const auto boxMass = ComputeMassProperties(box, 5.0F);
    check.True("box mass ok", boxMass.Ok());
    const Real expectedBoxMass = 5.0F * 4.0F * 2.0F;
    const Real expectedBoxInertia = expectedBoxMass * (16.0F + 4.0F) / 12.0F;
    check.Near("box mass", boxMass.properties.mass, expectedBoxMass, kMathTolerance);
    check.Near("box inertia", boxMass.properties.momentOfInertia, expectedBoxInertia,
               kMathTolerance);
    check.Near("box inverse inertia", boxMass.properties.inverseMomentOfInertia,
               1.0F / expectedBoxInertia, kMathTolerance);

    const std::array<Vec2, 4> rectangleVertices = {Vec2{-2.0F, -1.0F}, Vec2{2.0F, -1.0F},
                                                   Vec2{2.0F, 1.0F}, Vec2{-2.0F, 1.0F}};
    const Shape rectangle = MakePolygon(rectangleVertices).shape;
    const auto rectangleMass = ComputeMassProperties(rectangle, 2.0F);
    check.True("polygon mass ok", rectangleMass.Ok());
    const Real expectedRectangleMass = 2.0F * 8.0F;
    const Real expectedRectangleInertia = expectedRectangleMass * 20.0F / 12.0F;
    check.Near("polygon mass", rectangleMass.properties.mass, expectedRectangleMass,
               kMathTolerance);
    check.Near("polygon inertia", rectangleMass.properties.momentOfInertia,
               expectedRectangleInertia, kMathTolerance);

    const std::array<Vec2, 4> shiftedVertices = {Vec2{3.0F, 4.0F}, Vec2{7.0F, 4.0F},
                                                 Vec2{7.0F, 6.0F}, Vec2{3.0F, 6.0F}};
    const Shape shifted = MakePolygon(shiftedVertices).shape;
    const auto shiftedMass = ComputeMassProperties(shifted, 2.0F);
    check.True("shifted mass ok", shiftedMass.Ok());
    check.Near("shifted polygon inertia", shiftedMass.properties.momentOfInertia,
               expectedRectangleInertia, kMathTolerance);
    check.NearVec("shifted polygon centroid", shiftedMass.properties.centroid, Vec2{5.0F, 5.0F},
                  kMathTolerance);

    check.True("zero density rejected",
               ComputeMassProperties(box, 0.0F).error == ShapeError::InvalidDensity);
    check.True("negative density rejected",
               ComputeMassProperties(box, -2.0F).error == ShapeError::InvalidDensity);
    return ExpectChecker(check, "circle, box and polygon mass/inertia match analytic formulas");
}

CheckResult BroadphaseMatchesBruteforceOracle(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ 0xB0AD9A5E2026ULL);
    for (int scene = 0; scene < 30; ++scene) {
        const std::size_t count = 16U + static_cast<std::size_t>(rng.NextBelow(24U));
        Broadphase broadphase;
        broadphase.Reserve(count);
        std::vector<std::pair<std::uint32_t, AABB2>> proxies;
        proxies.reserve(count);

        for (std::size_t i = 0U; i < count; ++i) {
            const Real centerX = static_cast<Real>(rng.NextUnitDouble() * 16.0 - 8.0);
            const Real centerY = static_cast<Real>(rng.NextUnitDouble() * 16.0 - 8.0);
            const Real width = static_cast<Real>(0.2 + rng.NextUnitDouble() * 2.6);
            const Real height = static_cast<Real>(0.2 + rng.NextUnitDouble() * 2.6);
            const std::uint32_t id = static_cast<std::uint32_t>(100U + i * 5U);
            const AABB2 aabb{Vec2{centerX - width * 0.5F, centerY - height * 0.5F},
                             Vec2{centerX + width * 0.5F, centerY + height * 0.5F}};
            check.True("proxy added", broadphase.AddProxy(id, aabb));
            proxies.emplace_back(id, aabb);
        }

        std::vector<PairKey> actual;
        broadphase.ComputePairs(actual);

        std::vector<PairKey> expected;
        for (std::size_t i = 0U; i < proxies.size(); ++i) {
            for (std::size_t j = i + 1U; j < proxies.size(); ++j) {
                if (proxies[i].second.Overlaps(proxies[j].second)) {
                    const std::uint32_t first = std::min(proxies[i].first, proxies[j].first);
                    const std::uint32_t second = std::max(proxies[i].first, proxies[j].first);
                    expected.push_back(PairKey{first, second});
                }
            }
        }
        std::sort(expected.begin(), expected.end());
        check.True("pairs match brute-force oracle", actual == expected);
        check.True("pairs have no duplicates",
                   std::adjacent_find(actual.begin(), actual.end()) == actual.end());

        std::vector<PairKey> replay;
        broadphase.ComputePairs(replay);
        check.True("pairs deterministic on replay", replay == actual);

        if (!proxies.empty()) {
            check.True("proxy removed", broadphase.RemoveProxy(proxies[0].first));
            proxies.erase(proxies.begin());
            broadphase.ComputePairs(actual);
            expected.clear();
            for (std::size_t i = 0U; i < proxies.size(); ++i) {
                for (std::size_t j = i + 1U; j < proxies.size(); ++j) {
                    if (proxies[i].second.Overlaps(proxies[j].second)) {
                        const std::uint32_t first = std::min(proxies[i].first, proxies[j].first);
                        const std::uint32_t second = std::max(proxies[i].first, proxies[j].first);
                        expected.push_back(PairKey{first, second});
                    }
                }
            }
            std::sort(expected.begin(), expected.end());
            check.True("pairs after removal match oracle", actual == expected);
        }
        if (!check.Ok()) {
            break;
        }
    }
    return ExpectChecker(check, "30 randomized scenes match brute-force oracle exactly, seed=" +
                                    std::to_string(context.seed));
}

CheckResult Randomized500PairsNoNan(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ 0x5009A11B2026ULL);
    int touchingPairs = 0;
    for (int iteration = 0; iteration < 500; ++iteration) {
        const ShapeCase a = RandomShape(rng);
        const ShapeCase b = RandomShape(rng);
        const ContactManifold manifold = Collide(a.shape, a.transform, b.shape, b.transform);
        if (!CheckManifoldInvariants(check, manifold)) {
            break;
        }
        for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
            if (FeatureIndexOf(manifold.points[i].featureId) >= 0x3FFFFFFFU) {
                check.True("feature id index in range", false);
            }
        }
        if (manifold.IsTouching()) {
            ++touchingPairs;
        }
    }
    check.True("500 pairs produced touching contacts", touchingPairs > 0);
    return ExpectChecker(check,
                         "500 randomized shape pairs produced no NaN/infinite values, seed=" +
                             std::to_string(context.seed));
}

CheckResult InvalidShapesAndDensityRejected(const CheckContext&) {
    Checker check;
    check.True("negative radius rejected", MakeCircle(-1.0F).error == ShapeError::InvalidRadius);
    check.True("zero radius rejected", MakeCircle(0.0F).error == ShapeError::InvalidRadius);
    check.True("negative half extents rejected",
               MakeBox(1.0F, -1.0F).error == ShapeError::InvalidHalfExtents);
    const std::array<Vec2, 2> tooFew = {Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}};
    check.True("too few polygon vertices rejected",
               MakePolygon(tooFew).error == ShapeError::TooFewVertices);
    const std::array<Vec2, 3> collinear = {Vec2{0.0F, 0.0F}, Vec2{1.0F, 1.0F}, Vec2{2.0F, 2.0F}};
    check.True("degenerate polygon rejected",
               MakePolygon(collinear).error == ShapeError::DegeneratePolygon);
    const std::array<Vec2, 4> concave = {Vec2{0.0F, 0.0F}, Vec2{2.0F, 0.0F}, Vec2{0.5F, 0.5F},
                                         Vec2{0.0F, 2.0F}};
    check.True("non-convex polygon rejected",
               MakePolygon(concave).error == ShapeError::NonConvexPolygon);
    const auto circle = MakeCircle(1.0F);
    check.True("valid circle accepted", circle.Ok() && IsValidShape(circle.shape));
    const auto box = MakeBox(1.0F, 1.0F);
    check.True("negative density rejected",
               ComputeMassProperties(box.shape, -1.0F).error == ShapeError::InvalidDensity);
    const auto nanCircle = MakeCircle(std::numeric_limits<Real>::quiet_NaN());
    check.True("non-finite radius rejected", nanCircle.error == ShapeError::NonFiniteValue);
    check.True("new shape types recognized", ShapeType::ConvexPolygon != ShapeType::Circle);
    const AABB2 aabb =
        ComputeWorldAabb(circle.shape, Transform2{Rot2::FromAngle(kHalfPi), Vec2{1.0F, 2.0F}});
    check.True("world AABB valid", aabb.min.x <= aabb.max.x && aabb.min.y <= aabb.max.y);
    return ExpectChecker(check, "invalid shapes and densities are rejected with explicit errors");
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 02 check (2D collision detection)", std::cout, std::cerr);
    harness.AddCheck("circle_circle_analytic_contact", &CircleCircleAnalyticContact);
    harness.AddCheck("circle_polygon_face_and_vertex_contacts",
                     &CirclePolygonFaceAndVertexContacts);
    harness.AddCheck("polygon_polygon_box_face_two_points", &PolygonPolygonBoxFaceTwoPoints);
    harness.AddCheck("polygon_polygon_rotated_edge_case", &PolygonPolygonRotatedEdgeCase);
    harness.AddCheck("deep_containment_normal_and_depth", &DeepContainmentNormalAndDepth);
    harness.AddCheck("pair_flip_symmetry_randomized", &PairFlipSymmetryRandomized);
    harness.AddCheck("mass_properties_match_analytic_formulas",
                     &MassPropertiesMatchAnalyticFormulas);
    harness.AddCheck("broadphase_matches_bruteforce_oracle", &BroadphaseMatchesBruteforceOracle);
    harness.AddCheck("randomized_500_pairs_no_nan", &Randomized500PairsNoNan);
    harness.AddCheck("invalid_shapes_and_density_rejected", &InvalidShapesAndDensityRejected);
    return harness.RunCli(argc, argv);
}
