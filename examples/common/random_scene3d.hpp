#pragma once

#include "deterministic_rng.hpp"

#include "vectors/collision/shapes3d.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/world3.hpp"

#include <array>
#include <cstdint>

namespace vectors::examples {

/// Knobs for the deterministic random 3D scene used by fuzz checks and tests.
struct RandomScene3DOptions {
    int minBodies = 4;
    int maxBodies = 9;
    Real minSpeed = 3.0F;
    Real maxSpeed = 7.0F;
    /// Probability in [0, 1] that a moving body uses Continuous collision.
    Real continuousChance = 0.35F;
    Real restitutionMax = 0.7F;
    bool includeSensors = false;
};

/// Fills an empty World3 with a deterministic random 3D scene: a static floor
/// and four walls plus dynamic/kinematic spheres, boxes, capsules and convex
/// hulls with finite, bounded geometry and motion. Returns false if any
/// definition is rejected by the world.
[[nodiscard]] inline bool BuildRandomScene3D(World3& world, DeterministicRng& rng,
                                             const RandomScene3DOptions& options = {}) {
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }

    const auto unit = [&rng]() noexcept { return static_cast<Real>(rng.NextUnitDouble()); };
    const auto range = [&unit](Real minimum, Real maximum) noexcept {
        return minimum + (maximum - minimum) * unit();
    };

    Material wallMaterial{};
    wallMaterial.friction = 0.6F;
    wallMaterial.restitution = 0.1F;

    const auto addStaticBox = [&world, &wallMaterial](const Vec3& halfExtents,
                                                      const Vec3& position) {
        const Shape3Result shape = MakeBox3(halfExtents);
        if (!shape.Ok()) {
            return false;
        }
        Body3Def def{};
        def.type = BodyType::Static;
        def.shape = shape.shape;
        def.transform = Transform3{Quat{}, position};
        def.density = 1.0F;
        def.material = wallMaterial;
        return world.AddBody(def).Ok();
    };

    if (!addStaticBox(Vec3{7.0F, 0.5F, 7.0F}, Vec3{0.0F, -0.5F, 0.0F})) {
        return false;
    }
    if (!addStaticBox(Vec3{0.5F, 4.0F, 7.0F}, Vec3{-6.5F, 4.0F, 0.0F}) ||
        !addStaticBox(Vec3{0.5F, 4.0F, 7.0F}, Vec3{6.5F, 4.0F, 0.0F}) ||
        !addStaticBox(Vec3{7.0F, 4.0F, 0.5F}, Vec3{0.0F, 4.0F, -6.5F}) ||
        !addStaticBox(Vec3{7.0F, 4.0F, 0.5F}, Vec3{0.0F, 4.0F, 6.5F})) {
        return false;
    }

    const int bodyRange =
        options.maxBodies > options.minBodies ? options.maxBodies - options.minBodies : 0;
    const int bodyCount =
        options.minBodies +
        static_cast<int>(rng.NextBelow(static_cast<std::uint64_t>(bodyRange + 1)));

    for (int index = 0; index < bodyCount; ++index) {
        Body3Def def{};
        Shape3Result shape{};
        const std::uint64_t shapeKind = rng.NextBelow(4U);
        if (shapeKind == 0U) {
            shape = MakeSphere(range(0.2F, 0.6F));
        } else if (shapeKind == 1U) {
            shape = MakeBox3(Vec3{range(0.2F, 0.6F), range(0.2F, 0.6F), range(0.2F, 0.6F)});
        } else if (shapeKind == 2U) {
            shape = MakeCapsule(range(0.15F, 0.35F), range(0.2F, 0.5F));
        } else {
            const Real halfX = range(0.15F, 0.5F);
            const Real halfY = range(0.15F, 0.5F);
            const Real halfZ = range(0.15F, 0.5F);
            const std::array<Vec3, 8> points = {
                Vec3{-halfX, -halfY, -halfZ}, Vec3{halfX, -halfY, -halfZ},
                Vec3{-halfX, halfY, -halfZ},  Vec3{halfX, halfY, -halfZ},
                Vec3{-halfX, -halfY, halfZ},  Vec3{halfX, -halfY, halfZ},
                Vec3{-halfX, halfY, halfZ},   Vec3{halfX, halfY, halfZ}};
            shape = MakeConvexHull(points);
        }
        if (!shape.Ok()) {
            return false;
        }
        def.shape = shape.shape;

        def.type = rng.NextBelow(6U) == 0U ? BodyType::Kinematic : BodyType::Dynamic;
        const Vec3 position{range(-5.0F, 5.0F), range(0.8F, 6.5F), range(-5.0F, 5.0F)};
        const Vec3 axis =
            Vec3{range(-1.0F, 1.0F), range(-1.0F, 1.0F), range(-1.0F, 1.0F)}.NormalizedOrZero();
        const Vec3 rotationAxis = axis.LengthSquared() > 0.0F ? axis : Vec3{1.0F, 0.0F, 0.0F};
        def.transform = Transform3{Quat::FromAxisAngle(rotationAxis, range(-kPi, kPi)), position};
        if (def.type == BodyType::Kinematic) {
            def.linearVelocity = Vec3{range(-3.0F, 3.0F), 0.0F, range(-3.0F, 3.0F)};
            def.angularVelocity = Vec3{};
        } else {
            def.linearVelocity = Vec3{range(-options.maxSpeed, options.maxSpeed),
                                      range(-0.5F * options.maxSpeed, 0.5F * options.maxSpeed),
                                      range(-options.maxSpeed, options.maxSpeed)};
            def.angularVelocity = Vec3{range(-2.0F, 2.0F), range(-2.0F, 2.0F), range(-2.0F, 2.0F)};
        }
        def.density = range(0.5F, 2.0F);
        def.material.friction = range(0.2F, 0.7F);
        def.material.restitution = range(0.0F, options.restitutionMax);
        def.linearDamping = range(0.0F, 0.15F);
        def.angularDamping = range(0.0F, 0.15F);
        if (static_cast<Real>(rng.NextBelow(1000U)) < options.continuousChance * 1000.0F) {
            def.motionQuality = MotionQuality::Continuous;
        }
        if (options.includeSensors && rng.NextBelow(8U) == 0U) {
            def.isSensor = true;
        }
        if (!world.AddBody(def).Ok()) {
            return false;
        }
    }
    return true;
}

} // namespace vectors::examples
