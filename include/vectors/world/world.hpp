#pragma once

#include "vectors/collision/collision_filter.hpp"
#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/shapes.hpp"
#include "vectors/constraints/joints.hpp"
#include "vectors/core/ids.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/world/debug_draw.hpp"
#include "vectors/world/snapshot.hpp"
#include "vectors/world/world_common.hpp"

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace vectors {

/// Default 2D gravity in m/s^2 (+Y up).
inline constexpr Vec2 kDefaultGravity{0.0F, -9.81F};

/// Debug/read-only view of a contact manifold generated during the last Step.
struct ContactView {
    BodyId bodyA{};
    BodyId bodyB{};
    ContactManifold manifold{};
};

/// Contact begin/end event. `bodyA` and `bodyB` are ordered by slot index
/// (bodyA index < bodyB index), and events in one step are ordered ascending by
/// (bodyA index, bodyB index). Sensor contacts report events without solver
/// response; `isSensor` is true when either body is a sensor.
struct ContactEvent {
    ContactEventType type = ContactEventType::Begin;
    BodyId bodyA{};
    BodyId bodyB{};
    bool isSensor = false;
};

/// Result of the nearest ray cast hit. `normal` is the outward surface normal
/// at the hit point in world space, opposing the ray direction.
struct RayCastHit {
    BodyId body{};
    Vec2 point{};
    Vec2 normal{};
    Real distance = 0.0F;
};

/// Headless 2D rigid body world with a fixed-step semi-implicit Euler loop.
///
/// Step(dt) integrates external forces into velocities for awake dynamic bodies,
/// runs translational continuous collision detection for moving bodies with
/// MotionQuality::Continuous, runs broadphase/narrowphase with filtering, sensors,
/// joints and joint collideConnected exclusion, solves awake islands with
/// sequential impulses and warm starting (joints and contacts), integrates
/// transforms, applies split impulse contact position correction, updates island
/// sleep state, stores warm-start data and emits deterministic begin/end contact
/// events. Continuous collision uses swept time-of-impact tests against static,
/// kinematic, dynamic and sleeping bodies that pass filtering and are not
/// connected by a collideConnected-disabled joint; sensors are excluded. When any
/// continuous impact is predicted in a step, every awake dynamic and kinematic
/// body advances only to the earliest impact fraction with a small target overlap;
/// the normal solver resolves the contact on the following step. Rotational
/// tunneling is not covered. If every dynamic body is asleep and no kinematic body
/// exists, the step returns early without broadphase, narrowphase or solver work.
/// Invalid dt is rejected without modifying the world. Bodies and their transforms
/// remain owned by the world; pointers returned by GetBody/GetJoint are invalidated
/// by AddBody or AddJoint.
class World {
public:
    World();
    ~World();

    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&&) noexcept;
    World& operator=(World&&) noexcept;

    /// Sets gravity after validating that both components are finite.
    [[nodiscard]] bool SetGravity(const Vec2& gravity) noexcept;
    [[nodiscard]] Vec2 Gravity() const noexcept;

    /// Adds a body after validating shape, material, density, damping,
    /// transform and velocity. Returns an explicit BodyError on failure.
    [[nodiscard]] BodyResult AddBody(const BodyDef& def);

    /// Removes a live body, its joints and cached contact pairs; returns false
    /// for unknown or stale handles. Dynamic bodies connected by removed joints
    /// are woken.
    [[nodiscard]] bool RemoveBody(BodyId id) noexcept;

    [[nodiscard]] bool ContainsBody(BodyId id) const noexcept;
    [[nodiscard]] std::uint32_t BodyCount() const noexcept;

    [[nodiscard]] const Body* GetBody(BodyId id) const noexcept;

    /// Sets transform and wakes a dynamic body so contacts and sleep state update.
    [[nodiscard]] bool SetTransform(BodyId id, const Transform2& transform) noexcept;
    [[nodiscard]] bool SetLinearVelocity(BodyId id, const Vec2& velocity) noexcept;
    [[nodiscard]] bool SetAngularVelocity(BodyId id, Real angularVelocity) noexcept;
    [[nodiscard]] bool SetMaterial(BodyId id, const Material& material) noexcept;

    /// Replaces collision filter and wakes a dynamic body.
    [[nodiscard]] bool SetFilter(BodyId id, const CollisionFilter& filter) noexcept;

    /// Sets the sensor flag and wakes a dynamic body. Sensors emit contact events
    /// but never produce contact constraints or impulses.
    [[nodiscard]] bool SetSensor(BodyId id, bool isSensor) noexcept;

    /// Wakes or forces sleep on a dynamic body. Forcing sleep zeroes velocities
    /// and clears pending forces. Returns false for unknown/stale or non-dynamic
    /// bodies.
    [[nodiscard]] bool SetBodyAwake(BodyId id, bool awake) noexcept;

    /// Accumulates a force until the end of the next Step. Dynamic bodies only;
    /// wakes a sleeping body.
    [[nodiscard]] bool ApplyForce(BodyId id, const Vec2& force) noexcept;

    /// Sets the collision-detection mode of a live body. Wakes a dynamic body so
    /// contacts and sleep state update.
    [[nodiscard]] bool SetMotionQuality(BodyId id, MotionQuality quality) noexcept;

    /// Accumulates a torque until the end of the next Step. Dynamic bodies only;
    /// wakes a sleeping body.
    [[nodiscard]] bool ApplyTorque(BodyId id, Real torque) noexcept;

    /// Applies an instantaneous linear impulse to the center of mass and wakes
    /// a sleeping body.
    [[nodiscard]] bool ApplyLinearImpulse(BodyId id, const Vec2& impulse) noexcept;

    /// Applies an instantaneous angular impulse and wakes a sleeping body.
    [[nodiscard]] bool ApplyAngularImpulse(BodyId id, Real impulse) noexcept;

    /// Applies a world-space impulse at a world-space point, producing torque,
    /// and wakes a sleeping body.
    [[nodiscard]] bool ApplyImpulseAtPoint(BodyId id, const Vec2& impulse,
                                           const Vec2& worldPoint) noexcept;

    /// Creates joints from validated definitions. Joint creation wakes both
    /// dynamic endpoint bodies. An error leaves the world unchanged.
    [[nodiscard]] JointResult AddDistanceJoint(const DistanceJointDef& def);
    [[nodiscard]] JointResult AddRevoluteJoint(const RevoluteJointDef& def);
    [[nodiscard]] JointResult AddPrismaticJoint(const PrismaticJointDef& def);
    [[nodiscard]] JointResult AddWeldJoint(const WeldJointDef& def);

    /// Removes a joint and wakes both dynamic endpoint bodies.
    [[nodiscard]] bool RemoveJoint(JointId id) noexcept;
    [[nodiscard]] bool ContainsJoint(JointId id) const noexcept;
    [[nodiscard]] std::uint32_t JointCount() const noexcept;

    /// Returns a live joint view or nullptr for unknown/stale handles.
    [[nodiscard]] const JointView* GetJoint(JointId id) const noexcept;

    /// Returns live joints in creation slot order.
    [[nodiscard]] std::span<const JointView> Joints() const noexcept;

    /// Advances the simulation by a fixed positive finite time step in seconds.
    /// Returns false without mutating the world for invalid dt.
    [[nodiscard]] bool Step(Real fixedDt) noexcept;

    [[nodiscard]] WorldStats Stats() const noexcept;

    /// Returns all body slots; inactive slots must be skipped.
    [[nodiscard]] std::span<const Body> Bodies() const noexcept;

    /// Returns non-sensor contact manifolds from the most recent successful Step.
    [[nodiscard]] std::span<const ContactView> Contacts() const noexcept;

    /// Returns deterministic begin/end contact events from the most recent Step.
    [[nodiscard]] std::span<const ContactEvent> ContactEvents() const noexcept;

    /// Casts a ray from `origin` along `direction` up to `maxDistance` meters.
    /// `direction` need not be normalized. Returns the nearest hit (ties favour
    /// the lower body slot) in `outHit`; returns false with no mutation for
    /// invalid input or when nothing is hit. An origin inside or on the boundary
    /// of a shape hits at distance 0 with the normal opposing the ray direction.
    [[nodiscard]] bool RayCast(const Vec2& origin, const Vec2& direction, Real maxDistance,
                               RayCastHit& outHit) const noexcept;

    /// Returns active bodies whose world AABB overlaps `region`, ordered by body
    /// slot index. Invalid (non-finite or inverted) regions return an empty list.
    [[nodiscard]] std::vector<BodyId> QueryAabb(const AABB2& region) const;

    /// Serializes the complete simulation state (gravity, body slots, handles,
    /// sleep timers, joints and warm-start caches) into a deterministic
    /// little-endian binary buffer. The format is versioned by
    /// kSnapshotFormatVersion and protected by a trailing checksum. Loading the
    /// snapshot into a fresh world and stepping it yields the same continuation
    /// as the original world. Last-step contact views and stats are transient
    /// and not included.
    [[nodiscard]] std::vector<std::uint8_t> SaveSnapshot() const;

    /// Replaces this world's state with a snapshot produced by SaveSnapshot.
    /// Returns an explicit error and leaves the world unchanged when the bytes
    /// are malformed, truncated, corrupted or incompatible.
    [[nodiscard]] SnapshotLoadResult LoadSnapshot(std::span<const std::uint8_t> data);

    /// Emits deterministic render-independent debug geometry through `draw`.
    /// Bodies are visited in slot order (selected shape outline, AABB, velocity
    /// and center-of-mass markers), then live joints in slot order, then the
    /// last step's contact points and normals. Ties and ordering never depend
    /// on pointer values. Does nothing for missing callbacks and never allocates
    /// beyond what the callback itself performs.
    void DrawDebug(const DebugDraw& draw, const DebugDrawOptions& options = {}) const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace vectors
