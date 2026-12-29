#pragma once

#include "vectors/core/ids.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

#include <cstdint>

namespace vectors {

/// Smallest accepted rigid distance-joint length in meters.
inline constexpr Real kMinDistanceJointLength = 1.0e-4F;

/// Smallest accepted prismatic local axis length (dimensionless).
inline constexpr Real kMinJointAxisLength = 1.0e-6F;

enum class JointType : std::uint8_t {
    Distance,
    Revolute,
    Prismatic,
    Weld,
};

enum class JointError : std::uint8_t {
    None,
    InvalidBody,
    SameBody,
    InvalidParameter,
    HandleExhausted,
};

/// Distance joint keeps two body-local anchors separated by a fixed length.
struct DistanceJointDef {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    /// Rigid anchor distance in meters; must be finite and positive.
    Real length = 1.0F;
    bool collideConnected = false;
};

/// Revolute joint pins two body-local anchors together at a shared point.
///
/// The angle is measured relative to the orientation at joint creation:
/// positive angles rotate body B relative to body A counter-clockwise.
struct RevoluteJointDef {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    bool collideConnected = false;
    bool enableLimit = false;
    /// Relative angle limits in radians, applied when enableLimit is true.
    Real lowerAngle = 0.0F;
    Real upperAngle = 0.0F;
    bool enableMotor = false;
    /// Target relative angular speed in rad/s.
    Real motorSpeed = 0.0F;
    /// Maximum absolute motor torque magnitude in N*m.
    Real maxMotorTorque = 0.0F;
};

/// Prismatic joint allows relative translation along body A's local axis.
///
/// The translation coordinate is zero when the anchors coincide; the relative
/// angle is locked to the orientation at joint creation.
struct PrismaticJointDef {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    /// Non-zero local axis on body A; normalized on creation.
    Vec2 localAxisA{1.0F, 0.0F};
    bool collideConnected = false;
    bool enableLimit = false;
    /// Translation limits in meters, applied when enableLimit is true.
    Real lowerTranslation = 0.0F;
    Real upperTranslation = 0.0F;
    bool enableMotor = false;
    /// Target relative axial speed in m/s.
    Real motorSpeed = 0.0F;
    /// Maximum absolute motor force magnitude in N.
    Real maxMotorForce = 0.0F;
};

/// Weld joint locks two body-local anchors together at a fixed relative angle.
struct WeldJointDef {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    bool collideConnected = false;
};

struct JointResult {
    JointId id{};
    JointError error = JointError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == JointError::None;
    }
};

[[nodiscard]] const char* JointErrorName(JointError error) noexcept;

/// Read-only joint view for debug drawing and scene inspection.
struct JointView {
    JointId id{};
    JointType type = JointType::Distance;
    BodyId bodyA{};
    BodyId bodyB{};
    bool collideConnected = false;
    Vec2 worldAnchorA{};
    Vec2 worldAnchorB{};
};

} // namespace vectors
