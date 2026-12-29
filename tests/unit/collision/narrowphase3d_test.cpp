#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <vectors/collision/contact_manifold.hpp>
#include <vectors/collision/contact_manifold3d.hpp>
#include <vectors/collision/narrowphase3d.hpp>
#include <vectors/collision/shapes3d.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec3.hpp>

#include "deterministic_rng.hpp"
#include "near.hpp"

namespace {

using vectors::Collide;
using vectors::CollideDetailed;
using vectors::CollisionResult3;
using vectors::ContactManifold3;
using vectors::ContactPoint3;
using vectors::FeatureKind3;
using vectors::FeatureKind3Of;
using vectors::IsValidShape3;
using vectors::kContactTolerance;
using vectors::kEpaMaxIterations;
using vectors::kGjkMaxIterations;
using vectors::kMathTolerance;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::NarrowphasePath3;
using vectors::Quat;
using vectors::Real;
using vectors::Shape3;
using vectors::Transform3;
using vectors::Vec3;
using vectors::examples::DeterministicRng;
using vectors::tests::Near;

constexpr Real kAnalyticTolerance = 1.0e-4F;
constexpr Real kGjkEpaTolerance = 2.0e-3F;
constexpr std::uint64_t kRandomSeed = 0x70A3D5EEDULL;

[[nodiscard]] bool IsFiniteVec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

[[nodiscard]] bool NearVec(const Vec3& actual, const Vec3& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance) &&
           Near(actual.z, expected.z, tolerance);
}

[[nodiscard]] Transform3 Pose(const Vec3& position, const Vec3& axis = Vec3{0.0F, 0.0F, 1.0F},
                              Real radians = 0.0F) {
    return Transform3{Quat::FromAxisAngle(axis, radians), position};
}

[[nodiscard]] Shape3 SphereShape(Real radius) {
    const auto result = MakeSphere(radius);
    REQUIRE(result.Ok());
    return result.shape;
}

[[nodiscard]] Shape3 BoxShape(const Vec3& halfExtents) {
    const auto result = MakeBox3(halfExtents);
    REQUIRE(result.Ok());
    return result.shape;
}

[[nodiscard]] Shape3 CapsuleShape(Real radius, Real halfHeight) {
    const auto result = MakeCapsule(radius, halfHeight);
    REQUIRE(result.Ok());
    return result.shape;
}

[[nodiscard]] Shape3 BoxHullShape(const Vec3& halfExtents) {
    std::vector<Vec3> points;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                points.push_back(Vec3{static_cast<Real>(sx) * halfExtents.x,
                                      static_cast<Real>(sy) * halfExtents.y,
                                      static_cast<Real>(sz) * halfExtents.z});
            }
        }
    }
    const auto result = MakeConvexHull(points);
    REQUIRE(result.Ok());
    return result.shape;
}

[[nodiscard]] Shape3 TetraHullShape(Real scale) {
    const std::vector<Vec3> points{Vec3{scale, scale, scale}, Vec3{scale, -scale, -scale},
                                   Vec3{-scale, scale, -scale}, Vec3{-scale, -scale, scale}};
    const auto result = MakeConvexHull(points);
    REQUIRE(result.Ok());
    return result.shape;
}

[[nodiscard]] Shape3 OctaHullShape(Real scale) {
    const std::vector<Vec3> points{Vec3{scale, 0.0F, 0.0F}, Vec3{-scale, 0.0F, 0.0F},
                                   Vec3{0.0F, scale, 0.0F}, Vec3{0.0F, -scale, 0.0F},
                                   Vec3{0.0F, 0.0F, scale}, Vec3{0.0F, 0.0F, -scale}};
    const auto result = MakeConvexHull(points);
    REQUIRE(result.Ok());
    return result.shape;
}

void CheckManifoldValid(const ContactManifold3& manifold) {
    REQUIRE(manifold.pointCount <= vectors::kMaxManifoldPoints3);
    if (manifold.pointCount == 0U) {
        REQUIRE(IsFiniteVec(manifold.normal));
        return;
    }
    REQUIRE(IsFiniteVec(manifold.normal));
    REQUIRE(Near(manifold.normal.Length(), 1.0F, 1.0e-4F));
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        const ContactPoint3& point = manifold.points[i];
        REQUIRE(IsFiniteVec(point.position));
        REQUIRE(std::isfinite(point.penetration));
        REQUIRE(point.penetration >= 0.0F);
        const FeatureKind3 kind = FeatureKind3Of(point.featureId);
        REQUIRE((kind == FeatureKind3::Vertex || kind == FeatureKind3::Edge ||
                 kind == FeatureKind3::Face));
    }
}

void CheckMaxPenetration(const ContactManifold3& manifold, Real expected, Real tolerance) {
    REQUIRE(manifold.pointCount > 0U);
    Real maximum = 0.0F;
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        maximum = std::max(maximum, manifold.points[i].penetration);
    }
    REQUIRE(Near(maximum, expected, tolerance));
}

} // namespace

TEST_CASE("Sphere-sphere contact matches the analytic oracle", "[collision][narrowphase3d]") {
    const Shape3 sphereA = SphereShape(1.0F);
    const Shape3 sphereB = SphereShape(1.0F);
    const Transform3 transformA = Pose(Vec3{0.0F, 0.0F, 0.0F});
    const Transform3 transformB = Pose(Vec3{1.5F, 0.0F, 0.0F});

    const CollisionResult3 result = CollideDetailed(sphereA, transformA, sphereB, transformB);
    CheckManifoldValid(result.manifold);
    REQUIRE(result.path == NarrowphasePath3::Analytic);
    REQUIRE(result.manifold.pointCount == 1U);
    REQUIRE(NearVec(result.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(result.manifold.points[0].penetration, 0.5F, kAnalyticTolerance));
    REQUIRE(
        NearVec(result.manifold.points[0].position, Vec3{0.75F, 0.0F, 0.0F}, kAnalyticTolerance));

    const CollisionResult3 flipped = CollideDetailed(sphereB, transformB, sphereA, transformA);
    CheckManifoldValid(flipped.manifold);
    REQUIRE(flipped.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(flipped.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(flipped.manifold.points[0].penetration, 0.5F, kAnalyticTolerance));
    REQUIRE(
        NearVec(flipped.manifold.points[0].position, Vec3{0.75F, 0.0F, 0.0F}, kAnalyticTolerance));

    {
        const CollisionResult3 separated = CollideDetailed(
            sphereA, transformA, sphereB, Pose(Vec3{2.0F + 10.0F * kContactTolerance, 0.0F, 0.0F}));
        REQUIRE_FALSE(separated.manifold.IsTouching());
        REQUIRE(separated.path == NarrowphasePath3::None);
    }

    // Just inside the contact tolerance counts as touching with zero depth.
    const CollisionResult3 touching = CollideDetailed(
        sphereA, transformA, sphereB, Pose(Vec3{2.0F + 0.5F * kContactTolerance, 0.0F, 0.0F}));
    REQUIRE(touching.manifold.IsTouching());
    REQUIRE(Near(touching.manifold.points[0].penetration, 0.0F, 1.0e-6F));

    // Concentric spheres have a deterministic unit normal and finite depth.
    const CollisionResult3 concentric =
        CollideDetailed(sphereA, transformA, SphereShape(2.0F), Pose(Vec3{}));
    CheckManifoldValid(concentric.manifold);
    REQUIRE(concentric.manifold.IsTouching());
    REQUIRE(Near(concentric.manifold.points[0].penetration, 3.0F, kAnalyticTolerance));
    REQUIRE(concentric.manifold.normal.LengthSquared() > 0.99F);
}

TEST_CASE("Sphere-box analytic contact handles faces, corners and containment",
          "[collision][narrowphase3d]") {
    const Shape3 box = BoxShape(Vec3{1.0F, 1.0F, 1.0F});
    const Transform3 boxTransform = Pose(Vec3{});
    const Shape3 sphere = SphereShape(0.5F);

    const CollisionResult3 face =
        CollideDetailed(sphere, Pose(Vec3{1.25F, 0.0F, 0.0F}), box, boxTransform);
    CheckManifoldValid(face.manifold);
    REQUIRE(face.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(face.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(face.manifold.points[0].penetration, 0.25F, kAnalyticTolerance));
    REQUIRE(
        NearVec(face.manifold.points[0].position, Vec3{0.875F, 0.0F, 0.0F}, kAnalyticTolerance));

    const CollisionResult3 flipped =
        CollideDetailed(box, boxTransform, sphere, Pose(Vec3{1.25F, 0.0F, 0.0F}));
    REQUIRE(flipped.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(flipped.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(flipped.manifold.points[0].penetration, 0.25F, kAnalyticTolerance));

    const CollisionResult3 corner =
        CollideDetailed(sphere, Pose(Vec3{1.2F, 1.2F, 1.2F}), box, boxTransform);
    CheckManifoldValid(corner.manifold);
    REQUIRE(corner.manifold.IsTouching());
    const Real cornerDistance = std::sqrt(3.0F * 0.2F * 0.2F);
    REQUIRE(Near(corner.manifold.points[0].penetration, 0.5F - cornerDistance, kAnalyticTolerance));
    const Real inverseRootThree = 1.0F / std::sqrt(3.0F);
    REQUIRE(NearVec(corner.manifold.normal,
                    Vec3{-inverseRootThree, -inverseRootThree, -inverseRootThree},
                    kAnalyticTolerance));

    const CollisionResult3 separated =
        CollideDetailed(sphere, Pose(Vec3{2.0F, 2.0F, 0.0F}), box, boxTransform);
    REQUIRE_FALSE(separated.manifold.IsTouching());

    const CollisionResult3 inside =
        CollideDetailed(sphere, Pose(Vec3{0.5F, 0.0F, 0.0F}), box, boxTransform);
    CheckManifoldValid(inside.manifold);
    REQUIRE(inside.manifold.IsTouching());
    REQUIRE(NearVec(inside.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(inside.manifold.points[0].penetration, 1.0F, kAnalyticTolerance));

    // Rotating the box by +90 degrees about Z turns its local +X face toward +Y.
    const Transform3 rotatedBox{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, vectors::kHalfPi),
                                Vec3{2.0F, 0.0F, 0.0F}};
    const CollisionResult3 rotatedFace =
        CollideDetailed(SphereShape(1.0F), Pose(Vec3{2.0F, 1.5F, 0.0F}), box, rotatedBox);
    CheckManifoldValid(rotatedFace.manifold);
    REQUIRE(rotatedFace.manifold.IsTouching());
    REQUIRE(NearVec(rotatedFace.manifold.normal, Vec3{0.0F, -1.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(rotatedFace.manifold.points[0].penetration, 0.5F, kAnalyticTolerance));
}

TEST_CASE("Sphere-capsule, capsule-capsule and capsule-box analytic contacts",
          "[collision][narrowphase3d]") {
    const Shape3 capsuleA = CapsuleShape(0.5F, 2.0F);
    const Transform3 identity = Pose(Vec3{});
    const Shape3 sphere = SphereShape(0.5F);

    const CollisionResult3 sphereCapsule =
        CollideDetailed(sphere, Pose(Vec3{0.9F, 0.0F, 0.0F}), capsuleA, identity);
    CheckManifoldValid(sphereCapsule.manifold);
    REQUIRE(sphereCapsule.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(sphereCapsule.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(sphereCapsule.manifold.points[0].penetration, 0.1F, kAnalyticTolerance));
    REQUIRE(NearVec(sphereCapsule.manifold.points[0].position, Vec3{0.45F, 0.0F, 0.0F},
                    kAnalyticTolerance));

    // Sphere near the upper cap: closest point is the segment endpoint.
    const CollisionResult3 sphereCap =
        CollideDetailed(sphere, Pose(Vec3{0.0F, 2.9F, 0.0F}), capsuleA, identity);
    CheckManifoldValid(sphereCap.manifold);
    REQUIRE(sphereCap.manifold.IsTouching());
    REQUIRE(NearVec(sphereCap.manifold.normal, Vec3{0.0F, -1.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(sphereCap.manifold.points[0].penetration, 0.1F, kAnalyticTolerance));

    const Shape3 capsuleB = CapsuleShape(0.5F, 2.0F);
    const CollisionResult3 capsuleCapsule =
        CollideDetailed(capsuleA, identity, capsuleB, Pose(Vec3{0.9F, 0.0F, 0.0F}));
    CheckManifoldValid(capsuleCapsule.manifold);
    REQUIRE(capsuleCapsule.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(capsuleCapsule.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(capsuleCapsule.manifold.points[0].penetration, 0.1F, kAnalyticTolerance));

    // Parallel/coincident segments must still produce a finite unit normal.
    const CollisionResult3 coincident = CollideDetailed(capsuleA, identity, capsuleB, identity);
    CheckManifoldValid(coincident.manifold);
    REQUIRE(coincident.manifold.IsTouching());
    REQUIRE(Near(coincident.manifold.points[0].penetration, 1.0F, kAnalyticTolerance));

    const Shape3 box = BoxShape(Vec3{1.0F, 1.0F, 1.0F});
    const CollisionResult3 capsuleBox =
        CollideDetailed(capsuleA, Pose(Vec3{1.2F, 0.0F, 0.0F}), box, identity);
    CheckManifoldValid(capsuleBox.manifold);
    REQUIRE(capsuleBox.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(capsuleBox.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(Near(capsuleBox.manifold.points[0].penetration, 0.3F, kAnalyticTolerance));
    REQUIRE(NearVec(capsuleBox.manifold.points[0].position, Vec3{0.85F, 0.0F, 0.0F},
                    kAnalyticTolerance));

    const CollisionResult3 capsuleBoxFlipped =
        CollideDetailed(box, identity, capsuleA, Pose(Vec3{1.2F, 0.0F, 0.0F}));
    REQUIRE(capsuleBoxFlipped.manifold.IsTouching());
    REQUIRE(NearVec(capsuleBoxFlipped.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, kAnalyticTolerance));

    const CollisionResult3 capsuleBoxSeparated =
        CollideDetailed(capsuleA, Pose(Vec3{1.51F, 0.0F, 0.0F}), box, identity);
    REQUIRE_FALSE(capsuleBoxSeparated.manifold.IsTouching());
}

TEST_CASE("Box-box face contact produces up to four points and matches SAT depth",
          "[collision][narrowphase3d]") {
    const Shape3 box = BoxShape(Vec3{1.0F, 1.0F, 1.0F});
    const Transform3 identity = Pose(Vec3{});

    const CollisionResult3 stacked =
        CollideDetailed(box, identity, box, Pose(Vec3{0.5F, 1.8F, 0.0F}));
    CheckManifoldValid(stacked.manifold);
    REQUIRE(stacked.path == NarrowphasePath3::Analytic);
    REQUIRE(NearVec(stacked.manifold.normal, Vec3{0.0F, 1.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(stacked.manifold.pointCount == 4U);
    CheckMaxPenetration(stacked.manifold, 0.2F, kAnalyticTolerance);
    for (std::uint8_t i = 0U; i < stacked.manifold.pointCount; ++i) {
        const ContactPoint3& point = stacked.manifold.points[i];
        REQUIRE(Near(point.position.y, 0.9F, kAnalyticTolerance));
        REQUIRE(Near(point.penetration, 0.2F, kAnalyticTolerance));
        REQUIRE(point.position.x >= -0.5F - kAnalyticTolerance);
        REQUIRE(point.position.x <= 1.0F + kAnalyticTolerance);
        REQUIRE(std::fabs(point.position.z) <= 1.0F + kAnalyticTolerance);
    }

    const CollisionResult3 flipped =
        CollideDetailed(box, Pose(Vec3{0.5F, 1.8F, 0.0F}), box, identity);
    CheckManifoldValid(flipped.manifold);
    REQUIRE(NearVec(flipped.manifold.normal, Vec3{0.0F, -1.0F, 0.0F}, kAnalyticTolerance));
    REQUIRE(flipped.manifold.pointCount == stacked.manifold.pointCount);
    CheckMaxPenetration(flipped.manifold, 0.2F, kAnalyticTolerance);
    for (std::uint8_t i = 0U; i < stacked.manifold.pointCount; ++i) {
        REQUIRE(NearVec(flipped.manifold.points[i].position, stacked.manifold.points[i].position,
                        kAnalyticTolerance));
        REQUIRE(Near(flipped.manifold.points[i].penetration, stacked.manifold.points[i].penetration,
                     kAnalyticTolerance));
    }

    // Rotated box about Y keeps the horizontal face contact; clipping yields an
    // octagon that is reduced deterministically to 4 points.
    const Transform3 rotated =
        Pose(Vec3{0.2F, 1.8F, -0.1F}, Vec3{0.0F, 1.0F, 0.0F}, vectors::kPi * 0.25F);
    const CollisionResult3 rotatedContact = CollideDetailed(box, identity, box, rotated);
    CheckManifoldValid(rotatedContact.manifold);
    REQUIRE(rotatedContact.manifold.IsTouching());
    REQUIRE(NearVec(rotatedContact.manifold.normal, Vec3{0.0F, 1.0F, 0.0F}, 1.0e-3F));
    REQUIRE(rotatedContact.manifold.pointCount == 4U);
    CheckMaxPenetration(rotatedContact.manifold, 0.2F, 1.0e-3F);

    // Rotated about Z and offset along X: closest feature is a face of A, and the
    // contact polygon has 1..4 points with the SAT penetration depth.
    const Transform3 skewed =
        Pose(Vec3{2.3F, 0.0F, 0.0F}, Vec3{0.0F, 0.0F, 1.0F}, vectors::kPi * 0.25F);
    const CollisionResult3 skewedContact = CollideDetailed(box, identity, box, skewed);
    CheckManifoldValid(skewedContact.manifold);
    REQUIRE(skewedContact.manifold.IsTouching());
    REQUIRE(NearVec(skewedContact.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, 1.0e-3F));
    REQUIRE(skewedContact.manifold.pointCount >= 1U);
    REQUIRE(skewedContact.manifold.pointCount <= 4U);
    const Real expectedDepth = 1.0F + std::sqrt(2.0F) - 2.3F;
    CheckMaxPenetration(skewedContact.manifold, expectedDepth, 1.0e-3F);

    // Deep concentric overlap must stay finite and bounded by four points.
    const CollisionResult3 deep = CollideDetailed(box, identity, box, identity);
    CheckManifoldValid(deep.manifold);
    REQUIRE(deep.manifold.IsTouching());
    REQUIRE(deep.manifold.pointCount == 4U);
    CheckMaxPenetration(deep.manifold, 2.0F, kAnalyticTolerance);

    const CollisionResult3 separated =
        CollideDetailed(box, identity, box, Pose(Vec3{2.01F, 0.0F, 0.0F}));
    REQUIRE_FALSE(separated.manifold.IsTouching());

    // Touching face without penetration still emits a zero-depth manifold.
    const CollisionResult3 touching =
        CollideDetailed(box, identity, box, Pose(Vec3{0.0F, 2.0F, 0.0F}));
    REQUIRE(touching.manifold.IsTouching());
    CheckMaxPenetration(touching.manifold, 0.0F, 1.0e-6F);
}

TEST_CASE("GJK/EPA hull contacts match the analytic box and sphere oracles",
          "[collision][narrowphase3d]") {
    const Shape3 hull = BoxHullShape(Vec3{1.0F, 1.0F, 1.0F});
    const Shape3 box = BoxShape(Vec3{1.0F, 1.0F, 1.0F});
    const Shape3 sphere = SphereShape(0.5F);

    const Transform3 hullPose = Pose(Vec3{0.0F, 0.0F, 0.0F});
    const Transform3 boxPose = Pose(Vec3{0.5F, 1.8F, 0.0F});
    const CollisionResult3 hullBox = CollideDetailed(hull, hullPose, box, boxPose);
    CheckManifoldValid(hullBox.manifold);
    REQUIRE(hullBox.path == NarrowphasePath3::GjkEpa);
    REQUIRE(hullBox.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
    REQUIRE(hullBox.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
    REQUIRE(hullBox.manifold.IsTouching());

    const CollisionResult3 analyticBox = CollideDetailed(box, hullPose, box, boxPose);
    REQUIRE(analyticBox.manifold.IsTouching());
    CheckMaxPenetration(hullBox.manifold, 0.2F, kGjkEpaTolerance);
    REQUIRE(NearVec(hullBox.manifold.normal, analyticBox.manifold.normal, kGjkEpaTolerance));

    const CollisionResult3 hullHull =
        CollideDetailed(hull, hullPose, BoxHullShape(Vec3{1.0F, 1.0F, 1.0F}), boxPose);
    CheckManifoldValid(hullHull.manifold);
    REQUIRE(hullHull.path == NarrowphasePath3::GjkEpa);
    REQUIRE(hullHull.manifold.IsTouching());
    CheckMaxPenetration(hullHull.manifold, 0.2F, kGjkEpaTolerance);
    REQUIRE(NearVec(hullHull.manifold.normal, Vec3{0.0F, 1.0F, 0.0F}, kGjkEpaTolerance));

    const CollisionResult3 hullSphere =
        CollideDetailed(SphereShape(0.5F), Pose(Vec3{1.25F, 0.0F, 0.0F}), hull, hullPose);
    const CollisionResult3 analyticSphere =
        CollideDetailed(sphere, Pose(Vec3{1.25F, 0.0F, 0.0F}), box, hullPose);
    CheckManifoldValid(hullSphere.manifold);
    REQUIRE(hullSphere.path == NarrowphasePath3::GjkEpa);
    REQUIRE(hullSphere.manifold.IsTouching());
    REQUIRE(NearVec(hullSphere.manifold.normal, analyticSphere.manifold.normal, kGjkEpaTolerance));
    CheckMaxPenetration(hullSphere.manifold, analyticSphere.manifold.points[0].penetration,
                        kGjkEpaTolerance);
    REQUIRE(NearVec(hullSphere.manifold.points[0].position,
                    analyticSphere.manifold.points[0].position, 5.0e-3F));

    // Corner-contact sphere/hull: compare GJK/EPA against the analytic path.
    const CollisionResult3 cornerHull =
        CollideDetailed(SphereShape(0.5F), Pose(Vec3{1.2F, 1.2F, 1.2F}), hull, hullPose);
    const CollisionResult3 cornerAnalytic =
        CollideDetailed(sphere, Pose(Vec3{1.2F, 1.2F, 1.2F}), box, hullPose);
    REQUIRE(cornerHull.manifold.IsTouching());
    REQUIRE(cornerAnalytic.manifold.IsTouching());
    CheckMaxPenetration(cornerHull.manifold, cornerAnalytic.manifold.points[0].penetration,
                        kGjkEpaTolerance);
    // Curved sphere patches are approximated by a polytope; require the EPA
    // normal to align with the analytic diagonal normal within 2.5 degrees.
    REQUIRE(vectors::Dot(cornerHull.manifold.normal, cornerAnalytic.manifold.normal) >= 0.999F);

    const CollisionResult3 separatedHull = CollideDetailed(
        hull, hullPose, BoxHullShape(Vec3{1.0F, 1.0F, 1.0F}), Pose(Vec3{3.0F, 0.0F, 0.0F}));
    REQUIRE_FALSE(separatedHull.manifold.IsTouching());

    const CollisionResult3 tetraOcta = CollideDetailed(
        TetraHullShape(1.2F), Pose(Vec3{}), OctaHullShape(1.0F), Pose(Vec3{0.3F, 0.2F, 0.0F}));
    CheckManifoldValid(tetraOcta.manifold);
    REQUIRE(tetraOcta.manifold.IsTouching());
    REQUIRE(tetraOcta.path == NarrowphasePath3::GjkEpa);
}

TEST_CASE("Swapping A and B flips normals and preserves depth for random 3D pairs",
          "[collision][narrowphase3d]") {
    DeterministicRng rng(kRandomSeed);
    const std::array<Shape3, 5> shapes{SphereShape(0.7F), BoxShape(Vec3{0.8F, 0.5F, 0.6F}),
                                       CapsuleShape(0.4F, 0.9F),
                                       BoxHullShape(Vec3{0.7F, 0.7F, 0.7F}), TetraHullShape(0.8F)};
    int testedPairs = 0;
    int overlappingPairs = 0;
    for (int sample = 0; sample < 80; ++sample) {
        const std::size_t indexA = static_cast<std::size_t>(rng.NextBelow(shapes.size()));
        const std::size_t indexB = static_cast<std::size_t>(rng.NextBelow(shapes.size()));
        const Shape3& shapeA = shapes[indexA];
        const Shape3& shapeB = shapes[indexB];
        REQUIRE(IsValidShape3(shapeA));
        REQUIRE(IsValidShape3(shapeB));

        const Vec3 positionA{static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                             static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                             static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0)};
        const Vec3 offset{static_cast<Real>(rng.NextUnitDouble() * 2.4 - 1.2),
                          static_cast<Real>(rng.NextUnitDouble() * 2.4 - 1.2),
                          static_cast<Real>(rng.NextUnitDouble() * 2.4 - 1.2)};
        const Vec3 positionB = positionA + offset;
        const Vec3 axisA{static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0) + 0.01F};
        const Vec3 axisB{static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0) - 0.01F};
        const Transform3 transformA{
            Quat::FromAxisAngle(axisA, static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0)),
            positionA};
        const Transform3 transformB{
            Quat::FromAxisAngle(axisB, static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0)),
            positionB};

        const CollisionResult3 resultAB = CollideDetailed(shapeA, transformA, shapeB, transformB);
        const CollisionResult3 resultBA = CollideDetailed(shapeB, transformB, shapeA, transformA);
        CheckManifoldValid(resultAB.manifold);
        CheckManifoldValid(resultBA.manifold);
        REQUIRE(resultAB.manifold.IsTouching() == resultBA.manifold.IsTouching());
        REQUIRE(resultAB.path == resultBA.path);
        REQUIRE(resultAB.gjkIterations == resultBA.gjkIterations);
        REQUIRE(resultAB.epaIterations == resultBA.epaIterations);
        ++testedPairs;
        if (!resultAB.manifold.IsTouching()) {
            continue;
        }
        ++overlappingPairs;
        REQUIRE(resultAB.manifold.pointCount == resultBA.manifold.pointCount);
        REQUIRE(NearVec(resultAB.manifold.normal, -resultBA.manifold.normal, kGjkEpaTolerance));
        for (std::uint8_t i = 0U; i < resultAB.manifold.pointCount; ++i) {
            const ContactPoint3& pointAB = resultAB.manifold.points[i];
            const ContactPoint3& pointBA = resultBA.manifold.points[i];
            REQUIRE(Near(pointAB.penetration, pointBA.penetration, 1.0e-5F));
            REQUIRE(NearVec(pointAB.position, pointBA.position, 1.0e-5F));
            REQUIRE(pointAB.featureId == pointBA.featureId);
        }
    }
    REQUIRE(testedPairs == 80);
    REQUIRE(overlappingPairs >= 20);
}

TEST_CASE("Randomized convex pairs never produce NaN or non-unit normals",
          "[collision][narrowphase3d]") {
    DeterministicRng rng(kRandomSeed ^ 0xABCDEF0123ULL);
    const Shape3 sphere = SphereShape(0.6F);
    const Shape3 box = BoxShape(Vec3{0.7F, 0.6F, 0.5F});
    const Shape3 capsule = CapsuleShape(0.35F, 0.7F);
    const Shape3 hullBox = BoxHullShape(Vec3{0.75F, 0.55F, 0.65F});
    const Shape3 hullOcta = OctaHullShape(0.9F);
    const Shape3 hullTetra = TetraHullShape(0.9F);
    const std::array<Shape3, 6> shapes{sphere, box, capsule, hullBox, hullOcta, hullTetra};

    for (int sample = 0; sample < 250; ++sample) {
        const Shape3& shapeA = shapes[static_cast<std::size_t>(rng.NextBelow(shapes.size()))];
        const Shape3& shapeB = shapes[static_cast<std::size_t>(rng.NextBelow(shapes.size()))];
        const Vec3 positionA{static_cast<Real>(rng.NextUnitDouble() * 4.0 - 2.0),
                             static_cast<Real>(rng.NextUnitDouble() * 4.0 - 2.0),
                             static_cast<Real>(rng.NextUnitDouble() * 4.0 - 2.0)};
        const Vec3 offset{static_cast<Real>(rng.NextUnitDouble() * 2.6 - 1.3),
                          static_cast<Real>(rng.NextUnitDouble() * 2.6 - 1.3),
                          static_cast<Real>(rng.NextUnitDouble() * 2.6 - 1.3)};
        const Vec3 axisA{static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0)};
        const Vec3 axisB{static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0),
                         static_cast<Real>(rng.NextUnitDouble() * 2.0 - 1.0)};
        const Transform3 transformA{
            Quat::FromAxisAngle(axisA, static_cast<Real>(rng.NextUnitDouble() * 3.0 - 1.5)),
            positionA};
        const Transform3 transformB{
            Quat::FromAxisAngle(axisB, static_cast<Real>(rng.NextUnitDouble() * 3.0 - 1.5)),
            positionA + offset};

        const CollisionResult3 result = CollideDetailed(shapeA, transformA, shapeB, transformB);
        CheckManifoldValid(result.manifold);
        REQUIRE(result.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
        REQUIRE(result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        const ContactManifold3 again = Collide(shapeA, transformA, shapeB, transformB);
        REQUIRE(again.pointCount == result.manifold.pointCount);
    }
}

TEST_CASE("EPA deep overlap respects the iteration cap and keeps a valid normal",
          "[collision][narrowphase3d]") {
    const Shape3 hullA = BoxHullShape(Vec3{1.0F, 1.0F, 1.0F});
    const Shape3 hullB = BoxHullShape(Vec3{1.0F, 1.0F, 1.0F});
    int cappedSamples = 0;
    for (int sample = 0; sample < 48; ++sample) {
        const Real angle = static_cast<Real>(sample) * 0.13F;
        const Quat rotation =
            Quat::FromAxisAngle(Vec3{0.3F, 1.0F, -0.2F}.NormalizedOrZero(), angle);
        const Transform3 transformA{Pose(Vec3{})};
        const Transform3 transformB{rotation,
                                    Vec3{0.01F * static_cast<Real>(sample % 5), 0.0F, -0.01F}};
        const CollisionResult3 result = CollideDetailed(hullA, transformA, hullB, transformB);
        CheckManifoldValid(result.manifold);
        REQUIRE(result.path == NarrowphasePath3::GjkEpa);
        REQUIRE(result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        REQUIRE(result.manifold.IsTouching());
        REQUIRE(result.manifold.normal.LengthSquared() > 0.99F);
        REQUIRE(std::isfinite(result.manifold.points[0].penetration));
        // Deep interior overlap must report a depth well above the contact tolerance.
        REQUIRE(result.manifold.points[0].penetration > 100.0F * kContactTolerance);
        if (result.epaHitIterationCap) {
            ++cappedSamples;
            REQUIRE(result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        }
    }

    // Deeply concentric octahedral hulls: origin sits at the CSO center.
    const CollisionResult3 centered =
        CollideDetailed(OctaHullShape(1.0F), Pose(Vec3{}), OctaHullShape(1.0F), Pose(Vec3{}));
    CheckManifoldValid(centered.manifold);
    REQUIRE(centered.manifold.IsTouching());
    REQUIRE(centered.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
    REQUIRE(centered.manifold.normal.LengthSquared() > 0.99F);
    REQUIRE(std::isfinite(centered.manifold.points[0].penetration));
    REQUIRE(centered.manifold.points[0].penetration > 100.0F * kContactTolerance);
    (void)cappedSamples;
}
