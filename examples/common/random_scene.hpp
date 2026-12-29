#pragma once

#include "deterministic_rng.hpp"

#include "vectors/collision/shapes.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/world.hpp"

#include <array>
#include <cmath>
#include <cstdint>

namespace vectors::examples {

/// Knobs for the deterministic random scene used by fuzz checks and tests.
struct RandomSceneOptions {
    int minBodies = 3;
    int maxBodies = 8;
    Real minSpeed = 4.0F;
    Real maxSpeed = 8.0F;
    /// Probability in [0, 1] that a moving body uses Continuous collision.
    Real continuousChance = 0.35F;
    Real restitutionMax = 0.8F;
    bool includeSensors = false;
};

/// Fills an empty world with a deterministic random 2D scene: static ground and
/// side walls plus dynamic/kinematic circles, boxes and convex polygons with
/// finite, bounded geometry and motion. Returns false if any definition is
/// rejected by the world.
[[nodiscard]] inline bool BuildRandomScene(World& world, DeterministicRng& rng,
                                           const RandomSceneOptions& options = {}) {
    if (!world.SetGravity(Vec2{0.0F, -9.81F})) {
        return false;
    }

    const auto Unit = [&rng]() noexcept { return static_cast<Real>(rng.NextUnitDouble()); };
    const auto Range = [&Unit](Real minimum, Real maximum) noexcept {
        return minimum + (maximum - minimum) * Unit();
    };

    Material groundMaterial{};
    groundMaterial.friction = 0.6F;
    groundMaterial.restitution = 0.1F;
    BodyDef ground{};
    ground.type = BodyType::Static;
    ground.shape = MakeBox(6.0F, 0.5F).shape;
    ground.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
    ground.density = 1.0F;
    ground.material = groundMaterial;
    if (!world.AddBody(ground).Ok()) {
        return false;
    }

    for (int side = -1; side <= 1; side += 2) {
        BodyDef wall{};
        wall.type = BodyType::Static;
        wall.shape = MakeBox(0.5F, 4.0F).shape;
        wall.transform = Transform2{Rot2{}, Vec2{static_cast<Real>(side) * 6.5F, 4.0F}};
        wall.density = 1.0F;
        wall.material = groundMaterial;
        if (!world.AddBody(wall).Ok()) {
            return false;
        }
    }

    const int range =
        options.maxBodies > options.minBodies ? options.maxBodies - options.minBodies : 0;
    const int bodyCount =
        options.minBodies + static_cast<int>(rng.NextBelow(static_cast<std::uint64_t>(range + 1)));

    for (int index = 0; index < bodyCount; ++index) {
        BodyDef def{};
        const std::uint64_t shapeKind = rng.NextBelow(3U);
        if (shapeKind == 0U) {
            def.shape = MakeCircle(Range(0.2F, 0.7F)).shape;
        } else if (shapeKind == 1U) {
            def.shape = MakeBox(Range(0.2F, 0.6F), Range(0.2F, 0.6F)).shape;
        } else {
            const std::size_t vertexCount = 3U + static_cast<std::size_t>(rng.NextBelow(4U));
            std::array<Vec2, 6> vertices{};
            const Real radius = Range(0.3F, 0.6F);
            for (std::size_t vertex = 0U; vertex < vertexCount; ++vertex) {
                const Real theta =
                    kTwoPi * static_cast<Real>(vertex) / static_cast<Real>(vertexCount);
                vertices[vertex] = Vec2{radius * std::cos(theta), radius * std::sin(theta)};
            }
            def.shape = MakePolygon({vertices.data(), vertexCount}).shape;
        }

        def.type = rng.NextBelow(6U) == 0U ? BodyType::Kinematic : BodyType::Dynamic;
        const Vec2 position{Range(-4.5F, 4.5F), Range(0.8F, 7.0F)};
        const Real angle = Range(-kPi, kPi);
        def.transform = Transform2{Rot2::FromAngle(angle), position};
        if (def.type == BodyType::Kinematic) {
            def.linearVelocity = Vec2{Range(-3.0F, 3.0F), 0.0F};
            def.angularVelocity = 0.0F;
        } else {
            def.linearVelocity = Vec2{Range(-options.maxSpeed, options.maxSpeed),
                                      Range(-options.maxSpeed, options.maxSpeed)};
            def.angularVelocity = Range(-2.0F, 2.0F);
        }
        def.density = Range(0.5F, 2.0F);
        def.material.friction = Range(0.2F, 0.7F);
        def.material.restitution = Range(0.0F, options.restitutionMax);
        def.linearDamping = Range(0.0F, 0.15F);
        def.angularDamping = Range(0.0F, 0.15F);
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
