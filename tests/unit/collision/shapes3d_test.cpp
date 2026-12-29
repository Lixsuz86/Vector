#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <vectors/collision/shapes3d.hpp>
#include <vectors/math/aabb3.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec3.hpp>

#include "near.hpp"

namespace {

using vectors::AABB3;
using vectors::ComputeWorldAabb;
using vectors::ConvexHull;
using vectors::IsValidShape3;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::Quat;
using vectors::Real;
using vectors::Shape3;
using vectors::Shape3Error;
using vectors::Sphere;
using vectors::SupportPoint;
using vectors::Transform3;
using vectors::Vec3;
using vectors::tests::Near;

[[nodiscard]] bool NearVec(const Vec3& actual, const Vec3& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance) &&
           Near(actual.z, expected.z, tolerance);
}

[[nodiscard]] std::vector<Vec3> BoxHullPoints(const Vec3& halfExtents, const Vec3& center = {}) {
    std::vector<Vec3> points;
    points.reserve(8U);
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                points.push_back(center + Vec3{static_cast<Real>(sx) * halfExtents.x,
                                               static_cast<Real>(sy) * halfExtents.y,
                                               static_cast<Real>(sz) * halfExtents.z});
            }
        }
    }
    return points;
}

} // namespace

TEST_CASE("3D shape factories reject invalid input explicitly", "[collision][shapes3d]") {
    REQUIRE(MakeSphere(1.0F).Ok());
    REQUIRE(MakeSphere(0.0F).error == Shape3Error::InvalidRadius);
    REQUIRE(MakeSphere(-1.0F).error == Shape3Error::InvalidRadius);
    REQUIRE(MakeSphere(std::numeric_limits<Real>::quiet_NaN()).error ==
            Shape3Error::NonFiniteValue);

    REQUIRE(MakeBox3(Vec3{1.0F, 2.0F, 3.0F}).Ok());
    REQUIRE(MakeBox3(Vec3{1.0F, 0.0F, 3.0F}).error == Shape3Error::InvalidHalfExtents);
    REQUIRE(MakeBox3(Vec3{1.0F, 2.0F, -3.0F}).error == Shape3Error::InvalidHalfExtents);
    REQUIRE(MakeBox3(Vec3{1.0F, std::numeric_limits<Real>::infinity(), 3.0F}).error ==
            Shape3Error::NonFiniteValue);

    REQUIRE(MakeCapsule(0.5F, 1.0F).Ok());
    REQUIRE(MakeCapsule(0.5F, 0.0F).Ok());
    REQUIRE(MakeCapsule(0.0F, 1.0F).error == Shape3Error::InvalidRadius);
    REQUIRE(MakeCapsule(0.5F, -0.1F).error == Shape3Error::InvalidCapsule);
    REQUIRE(MakeCapsule(std::numeric_limits<Real>::quiet_NaN(), 1.0F).error ==
            Shape3Error::NonFiniteValue);

    const std::vector<Vec3> cubePoints = BoxHullPoints(Vec3{1.0F, 2.0F, 3.0F});
    const auto validHull = MakeConvexHull(cubePoints);
    REQUIRE(validHull.Ok());
    REQUIRE(validHull.shape.type == vectors::Shape3Type::ConvexHull);
    REQUIRE(IsValidShape3(validHull.shape));
    REQUIRE(validHull.shape.hull.vertexCount == 8U);
    REQUIRE(validHull.shape.hull.faceCount == 12U);
    REQUIRE(vectors::Shape3ErrorName(Shape3Error::None) != nullptr);

    const std::vector<Vec3> tooFew{Vec3{0.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F},
                                   Vec3{0.0F, 1.0F, 0.0F}};
    REQUIRE(MakeConvexHull(tooFew).error == Shape3Error::TooFewVertices);

    const std::vector<Vec3> coplanar{Vec3{0.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F},
                                     Vec3{0.0F, 1.0F, 0.0F}, Vec3{1.0F, 1.0F, 0.0F}};
    REQUIRE(MakeConvexHull(coplanar).error == Shape3Error::DegenerateHull);

    std::vector<Vec3> tooMany;
    for (int i = 0; i < 33; ++i) {
        const Real t = static_cast<Real>(i);
        tooMany.push_back(Vec3{t, t * t, std::sin(t) + t * 0.01F});
    }
    REQUIRE(MakeConvexHull(tooMany).error == Shape3Error::TooManyVertices);

    // Duplicates and interior points are discarded by the hull builder.
    std::vector<Vec3> withInterior = cubePoints;
    withInterior.push_back(Vec3{0.1F, -0.2F, 0.3F});
    withInterior.push_back(Vec3{1.0F, 2.0F, 3.0F});
    const auto compactHull = MakeConvexHull(withInterior);
    REQUIRE(compactHull.Ok());
    REQUIRE(compactHull.shape.hull.vertexCount == 8U);
    REQUIRE(compactHull.shape.hull.faceCount == 12U);
}

TEST_CASE("3D support mapping and world AABBs match analytic geometry", "[collision][shapes3d]") {
    const Shape3 sphere = MakeSphere(2.0F).shape;
    REQUIRE(NearVec(SupportPoint(sphere, Vec3{1.0F, 0.0F, 0.0F}), Vec3{2.0F, 0.0F, 0.0F},
                    kMathTolerance));
    REQUIRE(NearVec(SupportPoint(sphere, Vec3{0.0F, 3.0F, 0.0F}), Vec3{0.0F, 2.0F, 0.0F},
                    kMathTolerance));

    const Shape3 box = MakeBox3(Vec3{1.0F, 2.0F, 3.0F}).shape;
    REQUIRE(NearVec(SupportPoint(box, Vec3{1.0F, -1.0F, 1.0F}), Vec3{1.0F, -2.0F, 3.0F}, 0.0F));
    const Transform3 rotatedBox{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kHalfPi),
                                Vec3{5.0F, 1.0F, -2.0F}};
    const Vec3 worldSupport = SupportPoint(box, rotatedBox, Vec3{1.0F, 1.0F, 0.0F});
    // The world diagonal +X+Y maps to local +X-Y, selecting the local support
    // (x=1, y=-2, z=3), which rotates to world (2, 1, 3) plus the translation.
    REQUIRE(NearVec(worldSupport, Vec3{7.0F, 2.0F, 1.0F}, kMathTolerance));
    const AABB3 boxAabb = ComputeWorldAabb(box, rotatedBox);
    REQUIRE(NearVec(boxAabb.min, Vec3{5.0F - 2.0F, 1.0F - 1.0F, -2.0F - 3.0F}, kMathTolerance));
    REQUIRE(NearVec(boxAabb.max, Vec3{5.0F + 2.0F, 1.0F + 1.0F, -2.0F + 3.0F}, kMathTolerance));

    const Shape3 capsule = MakeCapsule(0.5F, 2.0F).shape;
    REQUIRE(NearVec(SupportPoint(capsule, Vec3{0.0F, 1.0F, 0.0F}), Vec3{0.0F, 2.5F, 0.0F},
                    kMathTolerance));
    REQUIRE(NearVec(SupportPoint(capsule, Vec3{0.0F, -1.0F, 0.0F}), Vec3{0.0F, -2.5F, 0.0F},
                    kMathTolerance));
    const Transform3 rotatedCapsule{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kHalfPi),
                                    Vec3{1.0F, 2.0F, 3.0F}};
    const AABB3 capsuleAabb = ComputeWorldAabb(capsule, rotatedCapsule);
    REQUIRE(NearVec(capsuleAabb.min, Vec3{1.0F - 2.5F, 2.0F - 0.5F, 3.0F - 0.5F}, kMathTolerance));
    REQUIRE(NearVec(capsuleAabb.max, Vec3{1.0F + 2.5F, 2.0F + 0.5F, 3.0F + 0.5F}, kMathTolerance));

    const Shape3 sphereAtOrigin = MakeSphere(1.5F).shape;
    const AABB3 sphereAabb =
        ComputeWorldAabb(sphereAtOrigin, Transform3{Quat{}, Vec3{1.0F, -2.0F, 3.0F}});
    REQUIRE(NearVec(sphereAabb.min, Vec3{-0.5F, -3.5F, 1.5F}, kMathTolerance));
    REQUIRE(NearVec(sphereAabb.max, Vec3{2.5F, -0.5F, 4.5F}, kMathTolerance));

    const auto hullResult = MakeConvexHull(BoxHullPoints(Vec3{1.0F, 2.0F, 3.0F}));
    REQUIRE(hullResult.Ok());
    const Shape3 hull = hullResult.shape;
    REQUIRE(NearVec(SupportPoint(hull, Vec3{1.0F, 1.0F, 1.0F}), Vec3{1.0F, 2.0F, 3.0F},
                    kMathTolerance));
    REQUIRE(NearVec(SupportPoint(hull, Vec3{-1.0F, 1.0F, 1.0F}), Vec3{-1.0F, 2.0F, 3.0F},
                    kMathTolerance));
    const Transform3 hullTransform{Quat{}, Vec3{2.0F, -1.0F, 0.5F}};
    const AABB3 hullAabb = ComputeWorldAabb(hull, hullTransform);
    REQUIRE(NearVec(hullAabb.min, Vec3{1.0F, -3.0F, -2.5F}, kMathTolerance));
    REQUIRE(NearVec(hullAabb.max, Vec3{3.0F, 1.0F, 3.5F}, kMathTolerance));

    // Invalid shapes return a degenerate zero AABB instead of NaNs.
    const Shape3 invalid = MakeSphere(0.0F).shape;
    const AABB3 invalidAabb = ComputeWorldAabb(invalid, Transform3{});
    REQUIRE(NearVec(invalidAabb.min, Vec3{}, 0.0F));
    REQUIRE(NearVec(invalidAabb.max, Vec3{}, 0.0F));
}
