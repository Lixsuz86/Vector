#pragma once

#include "vectors/collision/collision_filter.hpp"
#include "vectors/collision/contact_manifold3d.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/constraints/joints3d.hpp"
#include "vectors/core/ids.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/aabb3.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/debug_draw3d.hpp"
#include "vectors/world/world_common.hpp"

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace vectors {

/// Default 3D gravity in m/s^2 (+Y up).
inline constexpr Vec3 kDefaultGravity3{0.0F, -9.81F, 0.0F};

/// Debug/read-only view of a 3D contact manifold generated during the last Step.
struct ContactView3 {
    BodyId bodyA{};
    BodyId bodyB{};
    ContactManifold3 manifold{};
};

/// 3D contact begin/end event. `bodyA` and `bodyB` are ordered by slot index
/// (bodyA index < bodyB index), and events in one step are ordered ascending by
/// (bodyA index, bodyB index). Sensor contacts report events without solver
/// response; `isSensor` is true when either body is a sensor.
struct ContactEvent3 {
    ContactEventType type = ContactEventType::Begin;
    BodyId bodyA{};
    BodyId bodyB{};
    bool isSensor = false;
};

/// Result of the nearest 3D ray cast hit. `normal` is the outward surface normal
/// at the hit point in world space, opposing the ray direction.
struct RayCastHit3 {
    BodyId body{};
    Vec3 point{};
    Vec3 normal{};
    Real distance = 0.0F;
};

/// Headless 3D rigid body world with a fixed-step semi-implicit Euler loop.
///
/// Step(dt) integrates external forces and torques for awake dynamic bodies,
/// rebuilds the 3D sweep-and-prune broadphase, runs narrowphase with filtering,
/// sensors and joint collideConnected exclusion, solves awake islands with
/// sequential impulses and warm starting (contacts and joints), integrates
/// transforms, applies split-impulse contact position correction, updates island
/// sleep state, stores warm-start data and emits deterministic begin/end contact
/// events. Contacts use two perpendicular tangent axes with a Coulomb friction
/// pyramid (each tangent impulse is clamped independently to mu times the normal
/// impulse). If every dynamic body is asleep and no kinematic body exists, the
/// step returns early without broadphase, narrowphase or solver work. Invalid dt
/// is rejected without modifying the world. Bodies and their transforms remain
/// owned by the world; pointers returned by GetBody/GetJoint are invalidated by
/// AddBody or AddJoint. Translational continuous collision detection is
/// available through MotionQuality::Continuous: the earliest swept impact among
/// moving continuous bodies and their non-sensor, unfiltered targets clamps all
/// moving transforms for that step. Rotation is still integrated by the same
/// fraction, and rotational tunneling is outside the v1.0 contract.
class World3 {
public:
    World3();
    ~World3();

    World3(const World3&) = delete;
    World3& operator=(const World3&) = delete;
    World3(World3&&) noexcept;
    World3& operator=(World3&&) noexcept;

    /// Sets gravity after validating that every component is finite.
    [[nodiscard]] bool SetGravity(const Vec3& gravity) noexcept;
    [[nodiscard]] Vec3 Gravity() const noexcept;

    /// Adds a body after validating shape, material, density, damping,
    /// transform and velocity. Returns an explicit Body3Error on failure.
    [[nodiscard]] Body3Result AddBody(const Body3Def& def);

    /// Removes a live body, its joints and cached contact data; returns false
    /// for unknown or stale handles. Dynamic bodies connected by removed joints
    /// are woken.
    [[nodiscard]] bool RemoveBody(BodyId id) noexcept;

    [[nodiscard]] bool ContainsBody(BodyId id) const noexcept;
    [[nodiscard]] std::uint32_t BodyCount() const noexcept;

    [[nodiscard]] const Body3* GetBody(BodyId id) const noexcept;

    /// Sets transform and wakes a dynamic body so contacts and sleep state update.
    [[nodiscard]] bool SetTransform(BodyId id, const Transform3& transform) noexcept;
    [[nodiscard]] bool SetLinearVelocity(BodyId id, const Vec3& velocity) noexcept;
    [[nodiscard]] bool SetAngularVelocity(BodyId id, const Vec3& angularVelocity) noexcept;
    [[nodiscard]] bool SetMaterial(BodyId id, const Material& material) noexcept;

    /// Replaces collision filter and wakes a dynamic body.
    [[nodiscard]] bool SetFilter(BodyId id, const CollisionFilter& filter) noexcept;

    /// Sets the sensor flag and wakes a dynamic body. Sensors emit contact events
    /// but never produce contact constraints or impulses.
    [[nodiscard]] bool SetSensor(BodyId id, bool isSensor) noexcept;

    /// Selects discrete or translational continuous collision handling and wakes
    /// a dynamic body. Returns false for unknown or stale handles.
    [[nodiscard]] bool SetMotionQuality(BodyId id, MotionQuality quality) noexcept;

    /// Wakes or forces sleep on a dynamic body. Forcing sleep zeroes velocities
    /// and clears pending forces and torques. Returns false for unknown/stale or
    /// non-dynamic bodies.
    [[nodiscard]] bool SetBodyAwake(BodyId id, bool awake) noexcept;

    /// Accumulates a force until the end of the next Step. Dynamic bodies only;
    /// wakes a sleeping body.
    [[nodiscard]] bool ApplyForce(BodyId id, const Vec3& force) noexcept;

    /// Accumulates a torque until the end of the next Step. Dynamic bodies only;
    /// wakes a sleeping body.
    [[nodiscard]] bool ApplyTorque(BodyId id, const Vec3& torque) noexcept;

    /// Applies an instantaneous linear impulse to the center of mass and wakes
    /// a sleeping body.
    [[nodiscard]] bool ApplyLinearImpulse(BodyId id, const Vec3& impulse) noexcept;

    /// Applies an instantaneous angular impulse in world space and wakes a
    /// sleeping body.
    [[nodiscard]] bool ApplyAngularImpulse(BodyId id, const Vec3& impulse) noexcept;

    /// Applies a world-space impulse at a world-space point, producing torque,
    /// and wakes a sleeping body.
    [[nodiscard]] bool ApplyImpulseAtPoint(BodyId id, const Vec3& impulse,
                                           const Vec3& worldPoint) noexcept;

    /// Creates joints from validated definitions. Joint creation wakes both
    /// dynamic endpoint bodies. An error leaves the world unchanged.
    [[nodiscard]] Joint3Result AddBallSocketJoint(const BallSocketJoint3Def& def);
    [[nodiscard]] Joint3Result AddHingeJoint(const HingeJoint3Def& def);
    [[nodiscard]] Joint3Result AddSliderJoint(const SliderJoint3Def& def);
    [[nodiscard]] Joint3Result AddDistanceJoint(const DistanceJoint3Def& def);
    [[nodiscard]] Joint3Result AddFixedJoint(const FixedJoint3Def& def);

    /// Removes a joint and wakes both dynamic endpoint bodies.
    [[nodiscard]] bool RemoveJoint(JointId id) noexcept;
    [[nodiscard]] bool ContainsJoint(JointId id) const noexcept;
    [[nodiscard]] std::uint32_t JointCount() const noexcept;

    /// Returns a live joint view or nullptr for unknown/stale handles.
    [[nodiscard]] const Joint3View* GetJoint(JointId id) const noexcept;

    /// Returns live joints in creation slot order.
    [[nodiscard]] std::span<const Joint3View> Joints() const noexcept;

    /// Advances the simulation by a fixed positive finite time step in seconds.
    /// Returns false without mutating the world for invalid dt.
    [[nodiscard]] bool Step(Real fixedDt) noexcept;

    [[nodiscard]] WorldStats Stats() const noexcept;

    /// Returns all body slots; inactive slots must be skipped.
    [[nodiscard]] std::span<const Body3> Bodies() const noexcept;

    /// Returns non-sensor contact manifolds from the most recent successful Step.
    [[nodiscard]] std::span<const ContactView3> Contacts() const noexcept;

    /// Returns deterministic begin/end contact events from the most recent Step.
    [[nodiscard]] std::span<const ContactEvent3> ContactEvents() const noexcept;

    /// Casts a ray from `origin` along `direction` up to `maxDistance` meters.
    /// `direction` need not be normalized. Returns the nearest hit (ties favour
    /// the lower body slot) in `outHit`; returns false with no mutation for
    /// invalid input or when nothing is hit. An origin inside or on the boundary
    /// of a shape hits at distance 0 with the normal opposing the ray direction.
    [[nodiscard]] bool RayCast(const Vec3& origin, const Vec3& direction, Real maxDistance,
                               RayCastHit3& outHit) const noexcept;

    /// Returns active bodies whose world AABB overlaps `region`, ordered by body
    /// slot index. Invalid (non-finite or inverted) regions return an empty list.
    [[nodiscard]] std::vector<BodyId> QueryAabb(const AABB3& region) const;

    /// Emits deterministic render-independent 3D debug geometry through `draw`.
    /// Bodies are visited in slot order (wireframe shape, AABB, velocity and
    /// center-of-mass markers), then live joints in slot order, then the last
    /// step's contact points and normals. Ties and ordering never depend on
    /// pointer values. Does nothing for missing callbacks and never allocates
    /// beyond what the callback itself performs.
    void DrawDebug(const DebugDraw3& draw, const DebugDrawOptions3& options = {}) const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace vectors
