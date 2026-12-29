#pragma once

#include "vectors/core/ids.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"

#include <cstdint>

namespace vectors {

/// Smallest accepted 3D distance-joint length in meters.
inline constexpr Real kMinDistanceJoint3Length = 1.0e-4F;

/// Smallest accepted 3D joint local axis length (dimensionless).
inline constexpr Real kMinJoint3AxisLength = 1.0e-6F;

enum class Joint3Type : std::uint8_t {
    BallSocket,
    Hinge,
    Slider,
    Distance,
    Fixed,
};

enum class Joint3Error : std::uint8_t {
    None,
    InvalidBody,
    SameBody,
    InvalidParameter,
    HandleExhausted,
};

/// Ball-socket joint pins two body-local anchors together at a shared point.
struct BallSocketJoint3Def {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    bool collideConnected = false;
};

/// Hinge joint pins two anchors together and permits rotation about body A's
/// local axis only. The hinge angle is measured relative to the orientation at
/// joint creation and wraps to [-pi, pi]; positive angles rotate body B
/// relative to body A counter-clockwise about the world hinge axis.
struct HingeJoint3Def {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    /// Non-zero local axis on body A; normalized on creation.
    Vec3 localAxisA{0.0F, 1.0F, 0.0F};
    bool collideConnected = false;
    bool enableLimit = false;
    /// Relative hinge angle limits in radians, applied when enableLimit is true.
    Real lowerAngle = 0.0F;
    Real upperAngle = 0.0F;
    bool enableMotor = false;
    /// Target relative angular speed about the hinge axis in rad/s.
    Real motorSpeed = 0.0F;
    /// Maximum absolute motor torque magnitude in N*m.
    Real maxMotorTorque = 0.0F;
};

/// Slider joint allows relative translation along body A's local axis while
/// locking relative rotation.
///
/// The translation coordinate is zero when the anchors coincide.
struct SliderJoint3Def {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    /// Non-zero local axis on body A; normalized on creation.
    Vec3 localAxisA{1.0F, 0.0F, 0.0F};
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

/// Distance joint keeps two body-local anchors separated by a fixed length.
struct DistanceJoint3Def {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    /// Rigid anchor distance in meters; must be finite and positive.
    Real length = 1.0F;
    bool collideConnected = false;
};

/// Fixed joint locks two body-local anchors together and removes all relative
/// rotation.
struct FixedJoint3Def {
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    bool collideConnected = false;
};

struct Joint3Result {
    JointId id{};
    Joint3Error error = Joint3Error::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == Joint3Error::None;
    }
};

[[nodiscard]] const char* Joint3ErrorName(Joint3Error error) noexcept;

/// Read-only 3D joint view for debug drawing and scene inspection.
struct Joint3View {
    JointId id{};
    Joint3Type type = Joint3Type::BallSocket;
    BodyId bodyA{};
    BodyId bodyB{};
    bool collideConnected = false;
    Vec3 worldAnchorA{};
    Vec3 worldAnchorB{};
};

} // namespace vectors
