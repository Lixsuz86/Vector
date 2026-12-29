#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <vectors/collision/mass_properties3d.hpp>
#include <vectors/collision/shapes3d.hpp>
#include <vectors/math/mat3.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/vec3.hpp>

#include "near.hpp"

namespace {

using vectors::ComputeMassProperties;
using vectors::kPi;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::MassProperties3;
using vectors::Real;
using vectors::Shape3Error;
using vectors::Vec3;
using vectors::tests::Near;

constexpr Real kMassRelativeTolerance = 1.0e-3F;
constexpr Real kInertiaTolerance = 1.0e-3F;

[[nodiscard]] bool NearVec(const Vec3& actual, const Vec3& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance) &&
           Near(actual.z, expected.z, tolerance);
}

[[nodiscard]] Real Tolerance(Real magnitude) {
    return kMassRelativeTolerance * (magnitude > 1.0F ? magnitude : 1.0F);
}

} // namespace

TEST_CASE("3D mass properties match analytic formulas", "[collision][mass3d]") {
    // Sphere: V = 4/3 pi r^3, I = 2/5 m r^2 on every axis.
    const Real sphereRadius = 0.75F;
    const Real sphereDensity = 2.5F;
    const auto sphereResult = ComputeMassProperties(MakeSphere(sphereRadius).shape, sphereDensity);
    REQUIRE(sphereResult.Ok());
    const MassProperties3& sphere = sphereResult.properties;
    const Real sphereVolume = (4.0F / 3.0F) * kPi * sphereRadius * sphereRadius * sphereRadius;
    const Real sphereMass = sphereDensity * sphereVolume;
    REQUIRE(Near(sphere.mass, sphereMass, Tolerance(sphereMass)));
    REQUIRE(Near(sphere.inverseMass, 1.0F / sphereMass, Tolerance(1.0F / sphereMass)));
    const Real sphereInertia = 0.4F * sphereMass * sphereRadius * sphereRadius;
    REQUIRE(Near(sphere.inertia.columns[0].x, sphereInertia, Tolerance(sphereInertia)));
    REQUIRE(Near(sphere.inertia.columns[1].y, sphereInertia, Tolerance(sphereInertia)));
    REQUIRE(Near(sphere.inertia.columns[2].z, sphereInertia, Tolerance(sphereInertia)));
    REQUIRE(Near(sphere.inertia.columns[0].y, 0.0F, kInertiaTolerance));
    REQUIRE(NearVec(sphere.centerOfMass, Vec3{}, kInertiaTolerance));

    // Box: m = rho w h d, Ix = m (h^2 + d^2) / 12.
    const Vec3 halfExtents{1.0F, 2.0F, 3.0F};
    const Real boxDensity = 1.75F;
    const auto boxResult = ComputeMassProperties(MakeBox3(halfExtents).shape, boxDensity);
    REQUIRE(boxResult.Ok());
    const MassProperties3& box = boxResult.properties;
    const Real width = 2.0F * halfExtents.x;
    const Real height = 2.0F * halfExtents.y;
    const Real depth = 2.0F * halfExtents.z;
    const Real boxMass = boxDensity * width * height * depth;
    REQUIRE(Near(box.mass, boxMass, Tolerance(boxMass)));
    const Real expectedBoxX = boxMass * (height * height + depth * depth) / 12.0F;
    const Real expectedBoxY = boxMass * (width * width + depth * depth) / 12.0F;
    const Real expectedBoxZ = boxMass * (width * width + height * height) / 12.0F;
    REQUIRE(Near(box.inertia.columns[0].x, expectedBoxX, Tolerance(expectedBoxX)));
    REQUIRE(Near(box.inertia.columns[1].y, expectedBoxY, Tolerance(expectedBoxY)));
    REQUIRE(Near(box.inertia.columns[2].z, expectedBoxZ, Tolerance(expectedBoxZ)));
    REQUIRE(Near(box.inertia.columns[0].y, 0.0F, kInertiaTolerance));

    // Capsule: cylinder + two hemispheres, analytic composite inertia about its
    // center of mass along the local Y axis.
    const Real capsuleRadius = 0.4F;
    const Real capsuleHalfHeight = 0.8F;
    const Real capsuleDensity = 3.0F;
    const auto capsuleResult =
        ComputeMassProperties(MakeCapsule(capsuleRadius, capsuleHalfHeight).shape, capsuleDensity);
    REQUIRE(capsuleResult.Ok());
    const MassProperties3& capsule = capsuleResult.properties;
    const Real r = capsuleRadius;
    const Real h = capsuleHalfHeight;
    const Real rho = capsuleDensity;
    const Real cylinderMass = rho * kPi * r * r * (2.0F * h);
    const Real hemisphereMass = rho * (2.0F / 3.0F) * kPi * r * r * r;
    const Real capsuleMass = cylinderMass + 2.0F * hemisphereMass;
    REQUIRE(Near(capsule.mass, capsuleMass, Tolerance(capsuleMass)));

    const Real cylinderInertiaY = 0.5F * cylinderMass * r * r;
    const Real cylinderInertiaX = cylinderMass * (3.0F * r * r + 4.0F * h * h) / 12.0F;
    const Real centroidOffset = 3.0F * r / 8.0F;
    const Real hemisphereInertiaPerpCenter = 0.4F * hemisphereMass * r * r;
    const Real hemisphereInertiaPerpCentroid =
        hemisphereInertiaPerpCenter - hemisphereMass * centroidOffset * centroidOffset;
    const Real capOffset = h + centroidOffset;
    const Real hemispherePairInertiaX =
        2.0F * (hemisphereInertiaPerpCentroid + hemisphereMass * capOffset * capOffset);
    const Real hemispherePairInertiaY = 0.8F * hemisphereMass * r * r;
    const Real expectedCapsuleX = cylinderInertiaX + hemispherePairInertiaX;
    const Real expectedCapsuleY = cylinderInertiaY + hemispherePairInertiaY;
    REQUIRE(Near(capsule.inertia.columns[0].x, expectedCapsuleX, Tolerance(expectedCapsuleX)));
    REQUIRE(Near(capsule.inertia.columns[1].y, expectedCapsuleY, Tolerance(expectedCapsuleY)));
    REQUIRE(Near(capsule.inertia.columns[2].z, expectedCapsuleX, Tolerance(expectedCapsuleX)));
    REQUIRE(Near(capsule.inertia.columns[1].x, 0.0F, kInertiaTolerance));
    REQUIRE(NearVec(capsule.centerOfMass, Vec3{}, kInertiaTolerance));

    // Inertia and inverse inertia multiply to identity.
    for (const MassProperties3* properties : {&sphere, &box, &capsule}) {
        const auto product = properties->inertia * properties->inverseInertia;
        REQUIRE(Near(product.columns[0].x, 1.0F, 1.0e-4F));
        REQUIRE(Near(product.columns[1].y, 1.0F, 1.0e-4F));
        REQUIRE(Near(product.columns[2].z, 1.0F, 1.0e-4F));
    }
}

TEST_CASE("Convex hull mass properties match the equivalent box", "[collision][mass3d]") {
    const Vec3 halfExtents{1.0F, 2.0F, 3.0F};
    const Vec3 center{5.0F, -3.0F, 2.0F};
    std::vector<Vec3> points;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                points.push_back(center + Vec3{static_cast<Real>(sx) * halfExtents.x,
                                               static_cast<Real>(sy) * halfExtents.y,
                                               static_cast<Real>(sz) * halfExtents.z});
            }
        }
    }
    const auto hullResult = MakeConvexHull(points);
    REQUIRE(hullResult.Ok());
    const Real density = 2.0F;
    const auto hullMass = ComputeMassProperties(hullResult.shape, density);
    const auto boxMass = ComputeMassProperties(MakeBox3(halfExtents).shape, density);
    REQUIRE(hullMass.Ok());
    REQUIRE(boxMass.Ok());
    REQUIRE(Near(hullMass.properties.mass, boxMass.properties.mass, 0.01F));
    REQUIRE(NearVec(hullMass.properties.centerOfMass, center, kInertiaTolerance));
    for (int column = 0; column < 3; ++column) {
        const std::size_t c = static_cast<std::size_t>(column);
        REQUIRE(Near(hullMass.properties.inertia.columns[c].x,
                     boxMass.properties.inertia.columns[c].x, 0.05F));
        REQUIRE(Near(hullMass.properties.inertia.columns[c].y,
                     boxMass.properties.inertia.columns[c].y, 0.05F));
        REQUIRE(Near(hullMass.properties.inertia.columns[c].z,
                     boxMass.properties.inertia.columns[c].z, 0.05F));
    }
}

TEST_CASE("3D mass properties reject invalid density and shapes", "[collision][mass3d]") {
    const auto sphere = MakeSphere(1.0F).shape;
    REQUIRE(ComputeMassProperties(sphere, 0.0F).error == Shape3Error::InvalidDensity);
    REQUIRE(ComputeMassProperties(sphere, -1.0F).error == Shape3Error::InvalidDensity);
    REQUIRE(ComputeMassProperties(sphere, std::numeric_limits<Real>::quiet_NaN()).error ==
            Shape3Error::NonFiniteValue);

    const auto invalid = MakeSphere(-1.0F).shape;
    REQUIRE_FALSE(ComputeMassProperties(invalid, 1.0F).Ok());
}
