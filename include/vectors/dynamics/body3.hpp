#pragma once

#include "vectors/collision/collision_filter.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/core/ids.hpp"
#include "vectors/dynamics/body_type.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/mat3.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"

#include <cstdint>

namespace vectors {

enum class Body3Error : std::uint8_t {
    None,
    InvalidShape,
    InvalidMaterial,
    InvalidDensity,
    InvalidDamping,
    InvalidTransform,
    InvalidVelocity,
    HandleExhausted,
};

/// Description accepted by World3::AddBody.
struct Body3Def {
    BodyType type = BodyType::Dynamic;
    Shape3 shape{};
    Transform3 transform{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    /// Uniform volume density in kg/m^3. Must be positive for every body type.
    Real density = 1.0F;
    Material material{};
    Real linearDamping = 0.0F;
    Real angularDamping = 0.0F;
    CollisionFilter filter{};
    /// Translational continuous collision selection for this body's motion.
    /// Discrete is the default; Continuous sweeps moving bodies so they stop at
    /// the earliest impact instead of tunneling through thin geometry.
    MotionQuality motionQuality = MotionQuality::Discrete;
    /// Sensors report contact begin/end events but never produce a physical response.
    bool isSensor = false;
};

/// Live 3D body state owned by World3.
///
/// `active` is false for recycled slots; iteration over World3::Bodies() must
/// skip inactive entries. Static and kinematic bodies have zero inverse mass
/// and zero inverse inertia; kinematic bodies are still integrated from their
/// velocity each step and ignore forces. Dynamic bodies start awake and sleep
/// as part of a single connected island when all island members stay slow for
/// kTimeToSleep seconds; sleeping bodies stop integrating until woken.
///
/// `centerOfMass` is expressed in the body's local frame relative to the
/// transform origin. `inertia` and `inverseInertia` are the local-frame
/// tensors about the center of mass; `inverseInertiaWorld` is the same tensor
/// rotated into world space and kept in sync by World3.
struct Body3 {
    BodyId id{};
    BodyType type = BodyType::Dynamic;
    Shape3 shape{};
    Material material{};
    Transform3 transform{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    Real linearDamping = 0.0F;
    Real angularDamping = 0.0F;
    Real density = 0.0F;
    Real mass = 0.0F;
    Real inverseMass = 0.0F;
    Vec3 centerOfMass{};
    Mat3 inertia{};
    Mat3 inverseInertia{};
    Mat3 inverseInertiaWorld{};
    Vec3 force{};
    Vec3 torque{};
    CollisionFilter filter{};
    MotionQuality motionQuality = MotionQuality::Discrete;
    bool isSensor = false;
    /// Dynamic bodies sleep after being slow long enough; static/kinematic bodies
    /// report false/true accordingly and are never counted as sleeping.
    bool awake = true;
    bool active = false;
};

struct Body3Result {
    BodyId id{};
    Body3Error error = Body3Error::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == Body3Error::None;
    }
};

[[nodiscard]] const char* Body3ErrorName(Body3Error error) noexcept;

} // namespace vectors
