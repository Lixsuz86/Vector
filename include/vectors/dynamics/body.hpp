#pragma once

#include "vectors/collision/collision_filter.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/core/ids.hpp"
#include "vectors/dynamics/body_type.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

#include <cstdint>

namespace vectors {

enum class BodyError : std::uint8_t {
    None,
    InvalidShape,
    InvalidMaterial,
    InvalidDensity,
    InvalidDamping,
    InvalidTransform,
    InvalidVelocity,
    HandleExhausted,
};

/// Description accepted by World::AddBody.
struct BodyDef {
    BodyType type = BodyType::Dynamic;
    Shape shape{};
    Transform2 transform{};
    Vec2 linearVelocity{};
    Real angularVelocity = 0.0F;
    /// Uniform area density in kg/m^2. Must be positive for every body type.
    Real density = 1.0F;
    Material material{};
    Real linearDamping = 0.0F;
    Real angularDamping = 0.0F;
    CollisionFilter filter{};
    /// Sensors report contact begin/end events but never produce a physical response.
    bool isSensor = false;
    /// Continuous swept collision for fast translational motion; defaults to Discrete.
    MotionQuality motionQuality = MotionQuality::Discrete;
};

/// Live body state owned by World.
///
/// `active` is false for recycled slots; iteration over World::Bodies() must
/// skip inactive entries. Static and kinematic bodies have zero inverse mass
/// and zero inverse inertia; kinematic bodies are still integrated from their
/// velocity each step and ignore forces. Dynamic bodies start awake and sleep
/// as part of a single connected island when all island members stay slow for
/// kTimeToSleep seconds; sleeping bodies stop integrating until woken.
struct Body {
    BodyId id{};
    BodyType type = BodyType::Dynamic;
    Shape shape{};
    Material material{};
    Transform2 transform{};
    Vec2 linearVelocity{};
    Real angularVelocity = 0.0F;
    Real linearDamping = 0.0F;
    Real angularDamping = 0.0F;
    Real density = 0.0F;
    Real mass = 0.0F;
    Real inverseMass = 0.0F;
    Real momentOfInertia = 0.0F;
    Real inverseMomentOfInertia = 0.0F;
    Vec2 centerOfMass{};
    Vec2 force{};
    Real torque = 0.0F;
    CollisionFilter filter{};
    bool isSensor = false;
    MotionQuality motionQuality = MotionQuality::Discrete;
    /// Dynamic bodies sleep after being slow long enough; static/kinematic bodies
    /// report false/true accordingly and are never counted as sleeping.
    bool awake = true;
    bool active = false;
};

struct BodyResult {
    BodyId id{};
    BodyError error = BodyError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == BodyError::None;
    }
};

[[nodiscard]] const char* BodyErrorName(BodyError error) noexcept;

} // namespace vectors
