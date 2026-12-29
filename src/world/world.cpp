#include "vectors/world/world.hpp"

#include "vectors/collision/broadphase.hpp"
#include "vectors/collision/mass_properties.hpp"
#include "vectors/collision/narrowphase.hpp"
#include "vectors/core/handle.hpp"
#include "vectors/math/rot2.hpp"

#include "collision/ccd.hpp"
#include "collision/collision_internal.hpp"
#include "world/snapshot_codec.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace vectors {

namespace {

[[nodiscard]] bool IsFiniteReal(Real value) noexcept {
    return std::isfinite(value);
}

[[nodiscard]] bool IsFiniteVec(const Vec2& value) noexcept {
    return IsFiniteReal(value.x) && IsFiniteReal(value.y);
}

[[nodiscard]] bool IsFiniteTransform(const Transform2& transform) noexcept {
    return IsFiniteVec(transform.Translation()) && IsFiniteReal(transform.Rotation().Cos()) &&
           IsFiniteReal(transform.Rotation().Sin());
}

[[nodiscard]] bool IsDynamic(const Body& body) noexcept {
    return body.type == BodyType::Dynamic;
}

// Below this magnitude a kinematic body is treated as stationary so sleeping
// islands attached to it are not woken by numerical noise.
constexpr Real kKinematicMotionTolerance = 1.0e-6F;

[[nodiscard]] bool IsMovingKinematic(const Body& body) noexcept {
    if (body.type != BodyType::Kinematic) {
        return false;
    }
    const Real linearSquared = body.linearVelocity.LengthSquared();
    return linearSquared > kKinematicMotionTolerance * kKinematicMotionTolerance ||
           std::fabs(body.angularVelocity) > kKinematicMotionTolerance;
}

[[nodiscard]] Vec2 WorldCenterOfMass(const Body& body) noexcept {
    return body.transform.Translation() + body.transform.Rotation() * body.centerOfMass;
}

[[nodiscard]] Vec2 PointVelocity(const Body& body, const Vec2& leverArm) noexcept {
    return body.linearVelocity + Cross(body.angularVelocity, leverArm);
}

void ApplyImpulseToBody(Body& body, const Vec2& leverArm, const Vec2& impulse) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    body.linearVelocity += impulse * body.inverseMass;
    body.angularVelocity += body.inverseMomentOfInertia * Cross(leverArm, impulse);
}

void ApplyAngularImpulseToBody(Body& body, Real impulse) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    body.angularVelocity += impulse * body.inverseMomentOfInertia;
}

void ApplyPseudoImpulseToVelocity(const Body& body, const Vec2& leverArm, const Vec2& impulse,
                                  Vec2& pseudoLinear, Real& pseudoAngular) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    pseudoLinear += impulse * body.inverseMass;
    pseudoAngular += body.inverseMomentOfInertia * Cross(leverArm, impulse);
}

[[nodiscard]] Real EffectiveMass(const Vec2& leverArm, const Vec2& axis,
                                 const Body& body) noexcept {
    const Real cross = Cross(leverArm, axis);
    return body.inverseMass + body.inverseMomentOfInertia * cross * cross;
}

[[nodiscard]] Real RelativeRotationAngle(const Body& bodyA, const Body& bodyB) noexcept {
    const Rot2 relative = bodyB.transform.Rotation() * bodyA.transform.Rotation().Inverse();
    return relative.Angle();
}

[[nodiscard]] Real ClampSymmetric(Real value, Real limit) noexcept {
    return std::clamp(value, -limit, limit);
}

[[nodiscard]] Vec2 ClampMagnitude(const Vec2& value, Real limit) noexcept {
    const Real length = value.Length();
    if (length <= limit || length <= 0.0F) {
        return value;
    }
    return value * (limit / length);
}

struct PointConstraint {
    Vec2 position{};
    Vec2 localPointA{};
    Vec2 localPointB{};
    Real penetration = 0.0F;
    Real normalImpulse = 0.0F;
    Real tangentImpulse = 0.0F;
    Real pseudoImpulse = 0.0F;
    Real normalMass = 0.0F;
    Real tangentMass = 0.0F;
    Real restitutionBias = 0.0F;
};

struct ContactConstraint {
    std::uint32_t indexA = 0U;
    std::uint32_t indexB = 0U;
    std::uint64_t idAValue = 0U;
    std::uint64_t idBValue = 0U;
    Vec2 normal{};
    Vec2 tangent{};
    Vec2 rA[2]{};
    Vec2 rB[2]{};
    PointConstraint points[2]{};
    Real friction = 0.0F;
    Real restitution = 0.0F;
    std::uint8_t pointCount = 0U;
};

struct CacheEntry {
    std::uint64_t idAValue = 0U;
    std::uint64_t idBValue = 0U;
    std::uint8_t pointIndex = 0U;
    Vec2 localPointA{};
    Vec2 localPointB{};
    Real normalImpulse = 0.0F;
    Real tangentImpulse = 0.0F;
};

struct TouchingPair {
    std::uint32_t indexA = 0U;
    std::uint32_t indexB = 0U;
    bool isSensor = false;
};

[[nodiscard]] constexpr bool PairLess(TouchingPair a, TouchingPair b) noexcept {
    if (a.indexA != b.indexA) {
        return a.indexA < b.indexA;
    }
    return a.indexB < b.indexB;
}

struct JointRecord {
    JointId id{};
    BodyId bodyA{};
    BodyId bodyB{};
    JointType type = JointType::Distance;
    bool active = false;
    bool collideConnected = false;
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    Vec2 localAxisA{1.0F, 0.0F};
    Real length = 1.0F;
    Real referenceAngle = 0.0F;
    bool enableLimit = false;
    Real lower = 0.0F;
    Real upper = 0.0F;
    bool enableMotor = false;
    Real motorSpeed = 0.0F;
    Real maxMotorForceOrTorque = 0.0F;

    // Per-step solver cache.
    Vec2 rA{};
    Vec2 rB{};
    Vec2 worldAnchorA{};
    Vec2 worldAnchorB{};
    Vec2 axis{1.0F, 0.0F};
    Vec2 perp{0.0F, 1.0F};
    Real jointAngle = 0.0F;
    Real translation = 0.0F;
    Real massAxis = 0.0F;
    Real angularMass = 0.0F;
    Real invK11 = 0.0F;
    Real invK12 = 0.0F;
    Real invK22 = 0.0F;
    int limitState = 0;

    // Accumulated impulses for warm starting.
    Real distanceImpulse = 0.0F;
    Vec2 pointImpulse{};
    Real perpImpulse = 0.0F;
    Real angularImpulse = 0.0F;
    Real motorImpulse = 0.0F;
    Real lowerImpulse = 0.0F;
    Real upperImpulse = 0.0F;
};

/// Maximum local-space anchor movement for reusing a warm-start impulse.
/// Large enough to follow sliding contacts between small steps, small enough
/// to reject mirrored corners when a near-symmetric face contact flips order.
constexpr Real kContactMatchDistance = 0.1F;

constexpr Real kDirectionTolerance = 1.0e-8F;
constexpr Real kShapeInsideTolerance = 1.0e-6F;

const CacheEntry* FindCacheEntry(const std::vector<CacheEntry>& cache, std::uint64_t idAValue,
                                 std::uint64_t idBValue, const Vec2& localPointA,
                                 const Vec2& localPointB) noexcept {
    if (cache.empty()) {
        return nullptr;
    }
    const auto lower = std::lower_bound(
        cache.begin(), cache.end(), std::pair<std::uint64_t, std::uint64_t>{idAValue, idBValue},
        [](const CacheEntry& entry, const std::pair<std::uint64_t, std::uint64_t>& key) noexcept {
            if (entry.idAValue != key.first) {
                return entry.idAValue < key.first;
            }
            return entry.idBValue < key.second;
        });

    const Real maxDistanceSquared = kContactMatchDistance * kContactMatchDistance;
    const CacheEntry* best = nullptr;
    Real bestDistanceSquared = maxDistanceSquared * 2.0F;
    for (auto it = lower; it != cache.end() && it->idAValue == idAValue && it->idBValue == idBValue;
         ++it) {
        const Vec2 deltaA = it->localPointA - localPointA;
        const Vec2 deltaB = it->localPointB - localPointB;
        if (deltaA.LengthSquared() > maxDistanceSquared ||
            deltaB.LengthSquared() > maxDistanceSquared) {
            continue;
        }
        const Real distanceSquared = deltaA.LengthSquared() + deltaB.LengthSquared();
        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            best = &(*it);
        }
    }
    return best;
}

void IntegrateTransform(Body& body, const Vec2& linearVelocity, Real angularVelocity,
                        Real dt) noexcept {
    if (body.type == BodyType::Static) {
        return;
    }
    const Vec2 com = WorldCenterOfMass(body);
    const Vec2 newCom = com + linearVelocity * dt;
    const Rot2 newRotation = body.transform.Rotation() * Rot2::FromAngle(angularVelocity * dt);
    const Vec2 newOrigin = newCom - newRotation * body.centerOfMass;
    body.transform = Transform2{newRotation, newOrigin};
}

void WakeDynamicBody(Body& body, Real& sleepTimer) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    if (!body.awake) {
        body.awake = true;
    }
    sleepTimer = 0.0F;
}

} // namespace

struct World::Impl {
    HandlePool<BodyTag> handles;
    HandlePool<JointTag> jointHandles;
    std::vector<Body> bodies;
    std::vector<JointRecord> joints;
    std::vector<JointView> jointViews;

    // Per-body-slot solver scratch. Sized when body slots are created so Step
    // never allocates.
    std::vector<Vec2> pseudoLinear;
    std::vector<Real> pseudoAngular;
    std::vector<Real> sleepTimer;
    std::vector<std::uint32_t> parent;
    std::vector<std::uint8_t> wasAwake;
    std::vector<std::uint8_t> islandAwake;
    std::vector<std::uint8_t> islandSlow;
    std::vector<Real> islandTimer;

    Broadphase broadphase;
    std::vector<PairKey> pairs;
    std::vector<PairKey> blockedPairs;
    std::vector<ContactConstraint> constraints;
    std::vector<ContactView> contacts;
    std::vector<TouchingPair> previousTouching;
    std::vector<TouchingPair> currentTouching;
    std::vector<ContactEvent> events;
    std::vector<CacheEntry> previousCache;
    std::vector<CacheEntry> currentCache;

    WorldStats stats;
    Vec2 gravity = kDefaultGravity;
    std::uint32_t bodyCount = 0U;
    std::uint32_t jointCount = 0U;

    void ResizeBodySlots(std::size_t slots) {
        if (bodies.size() >= slots) {
            return;
        }
        bodies.resize(slots);
        pseudoLinear.resize(slots);
        pseudoAngular.resize(slots);
        sleepTimer.resize(slots);
        parent.resize(slots);
        wasAwake.resize(slots, 0U);
        islandAwake.resize(slots);
        islandSlow.resize(slots);
        islandTimer.resize(slots);
    }

    void ReserveForCount(std::size_t count) {
        handles.Reserve(count);
        bodies.reserve(count);
        pseudoLinear.reserve(count);
        pseudoAngular.reserve(count);
        sleepTimer.reserve(count);
        parent.reserve(count);
        wasAwake.reserve(count);
        islandAwake.reserve(count);
        islandSlow.reserve(count);
        islandTimer.reserve(count);

        broadphase.Reserve(count);
        // Dense scenes have O(n) broadphase pairs, so reserving the O(n^2)
        // worst case for every contact buffer wastes hundreds of megabytes at
        // 1000 bodies. Small worlds keep the exact worst case; large worlds
        // reserve a linear working set with generous headroom and rely on the
        // reserve-on-AddBody invariant for zero-allocation steps in practice.
        // (Pathological all-overlapping worlds grow once on their first step.)
        const std::size_t maxPairs = count > 1U ? count * (count - 1U) / 2U : 0U;
        constexpr std::size_t kSmallWorldThreshold = 64U;
        constexpr std::size_t kPairSlotsPerBody = 32U;
        const std::size_t pairSlots =
            count <= kSmallWorldThreshold ? maxPairs : count * kPairSlotsPerBody;
        pairs.reserve(pairSlots);
        constraints.reserve(pairSlots);
        contacts.reserve(pairSlots);
        previousTouching.reserve(pairSlots);
        currentTouching.reserve(pairSlots);
        events.reserve(pairSlots * 2U);
        previousCache.reserve(pairSlots * 2U);
        currentCache.reserve(pairSlots * 2U);
    }

    void ReserveForJoints(std::size_t count) {
        jointHandles.Reserve(count);
        joints.reserve(count);
        jointViews.reserve(count);
        blockedPairs.reserve(count);
    }

    void RefreshJointViews() noexcept;
    [[nodiscard]] Real ComputeCcdFraction(Real fixedDt) noexcept;
    void RemoveJointsForBody(BodyId removedId, std::uint32_t removedIndex) noexcept;
    void PurgeBodyFromCaches(BodyId removedId, std::uint32_t removedIndex) noexcept;
    [[nodiscard]] bool ValidateJointBodies(BodyId a, BodyId b, JointError& error) const noexcept;
};

Real World::Impl::ComputeCcdFraction(Real fixedDt) noexcept {
    const auto moving = [](const Body& body) noexcept {
        return (IsDynamic(body) && body.awake) || body.type == BodyType::Kinematic;
    };

    bool hasContinuous = false;
    for (const Body& body : bodies) {
        if (body.active && moving(body) && body.motionQuality == MotionQuality::Continuous) {
            hasContinuous = true;
            break;
        }
    }
    if (!hasContinuous) {
        return 1.0F;
    }

    Real minFraction = 1.0F;
    const std::size_t count = bodies.size();
    for (std::size_t i = 0U; i < count; ++i) {
        const Body& bodyA = bodies[i];
        if (!bodyA.active || !moving(bodyA) || bodyA.motionQuality != MotionQuality::Continuous) {
            continue;
        }
        const Vec2 displacementA = bodyA.linearVelocity * fixedDt;
        for (std::size_t j = 0U; j < count; ++j) {
            if (j == i) {
                continue;
            }
            const Body& bodyB = bodies[j];
            if (!bodyB.active || bodyA.isSensor || bodyB.isSensor) {
                continue;
            }
            if (!ShouldCollide(bodyA.filter, bodyB.filter)) {
                continue;
            }
            const PairKey pair{static_cast<std::uint32_t>(std::min(i, j)),
                               static_cast<std::uint32_t>(std::max(i, j))};
            if (std::binary_search(blockedPairs.begin(), blockedPairs.end(), pair)) {
                continue;
            }
            const bool bodyBMoving = moving(bodyB);
            const bool bodyBContinuous =
                bodyBMoving && bodyB.motionQuality == MotionQuality::Continuous;
            if (bodyBContinuous && j < i) {
                continue;
            }
            const Vec2 displacementB = bodyBMoving ? bodyB.linearVelocity * fixedDt : Vec2{};
            const detail::SweepResult sweep =
                detail::SweepShapes(bodyA.shape, bodyA.transform, displacementA, bodyB.shape,
                                    bodyB.transform, displacementB);
            if (sweep.hit && sweep.fraction < minFraction) {
                minFraction = sweep.fraction;
            }
        }
    }
    return minFraction;
}

void World::Impl::RefreshJointViews() noexcept {
    Impl& world = *this;
    world.jointViews.clear();
    for (const JointRecord& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        const Body* bodyA = world.handles.IsAlive(joint.bodyA)
                                ? &world.bodies[static_cast<std::size_t>(joint.bodyA.Index())]
                                : nullptr;
        const Body* bodyB = world.handles.IsAlive(joint.bodyB)
                                ? &world.bodies[static_cast<std::size_t>(joint.bodyB.Index())]
                                : nullptr;
        if (bodyA == nullptr || bodyB == nullptr) {
            continue;
        }
        JointView view{};
        view.id = joint.id;
        view.type = joint.type;
        view.bodyA = joint.bodyA;
        view.bodyB = joint.bodyB;
        view.collideConnected = joint.collideConnected;
        view.worldAnchorA = bodyA->transform.TransformPoint(joint.localAnchorA);
        view.worldAnchorB = bodyB->transform.TransformPoint(joint.localAnchorB);
        world.jointViews.push_back(view);
    }
}

void World::Impl::RemoveJointsForBody(BodyId removedId, std::uint32_t removedIndex) noexcept {
    Impl& world = *this;
    (void)removedIndex;
    for (JointRecord& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        if (joint.bodyA == removedId || joint.bodyB == removedId) {
            const BodyId survivor = joint.bodyA == removedId ? joint.bodyB : joint.bodyA;
            if (world.handles.IsAlive(survivor)) {
                Body& other = world.bodies[static_cast<std::size_t>(survivor.Index())];
                Real& timer = world.sleepTimer[static_cast<std::size_t>(survivor.Index())];
                WakeDynamicBody(other, timer);
            }
            (void)world.jointHandles.Release(joint.id);
            joint.active = false;
            if (world.jointCount > 0U) {
                --world.jointCount;
            }
        }
    }
}

void World::Impl::PurgeBodyFromCaches(BodyId removedId, std::uint32_t removedIndex) noexcept {
    Impl& world = *this;
    world.previousTouching.erase(
        std::remove_if(world.previousTouching.begin(), world.previousTouching.end(),
                       [removedIndex](const TouchingPair& pair) noexcept {
                           return pair.indexA == removedIndex || pair.indexB == removedIndex;
                       }),
        world.previousTouching.end());
    world.currentTouching.erase(
        std::remove_if(world.currentTouching.begin(), world.currentTouching.end(),
                       [removedIndex](const TouchingPair& pair) noexcept {
                           return pair.indexA == removedIndex || pair.indexB == removedIndex;
                       }),
        world.currentTouching.end());
    const std::uint64_t removedValue = removedId.Value();
    world.previousCache.erase(std::remove_if(world.previousCache.begin(), world.previousCache.end(),
                                             [removedValue](const CacheEntry& entry) noexcept {
                                                 return entry.idAValue == removedValue ||
                                                        entry.idBValue == removedValue;
                                             }),
                              world.previousCache.end());
    world.currentCache.erase(std::remove_if(world.currentCache.begin(), world.currentCache.end(),
                                            [removedValue](const CacheEntry& entry) noexcept {
                                                return entry.idAValue == removedValue ||
                                                       entry.idBValue == removedValue;
                                            }),
                             world.currentCache.end());
    world.events.erase(std::remove_if(world.events.begin(), world.events.end(),
                                      [removedId](const ContactEvent& event) noexcept {
                                          return event.bodyA == removedId ||
                                                 event.bodyB == removedId;
                                      }),
                       world.events.end());
    world.contacts.erase(std::remove_if(world.contacts.begin(), world.contacts.end(),
                                        [removedId](const ContactView& view) noexcept {
                                            return view.bodyA == removedId ||
                                                   view.bodyB == removedId;
                                        }),
                         world.contacts.end());
}

bool World::Impl::ValidateJointBodies(BodyId a, BodyId b, JointError& error) const noexcept {
    if (!handles.IsAlive(a) || !handles.IsAlive(b)) {
        error = JointError::InvalidBody;
        return false;
    }
    if (a == b) {
        error = JointError::SameBody;
        return false;
    }
    error = JointError::None;
    return true;
}

namespace {

constexpr std::uint8_t kSnapshotMagic[8] = {'V', 'E', 'C', 'T', 'S', 'N', 'A', 'P'};
constexpr std::size_t kSnapshotHeaderSize = 16U; // 8 magic + 4 version + 4 flags
constexpr std::uint32_t kSnapshotMaxSlots = 16384U;
constexpr Real kSnapshotRotationNormTolerance = 1.0e-2F;
constexpr std::uint32_t kInvalidSlot = 0xFFFFFFFFU;

[[nodiscard]] bool IsFiniteBodyState(const Body& body) noexcept {
    if (!IsFiniteTransform(body.transform) || !IsFiniteVec(body.linearVelocity) ||
        !IsFiniteReal(body.angularVelocity) || !IsFiniteReal(body.linearDamping) ||
        !IsFiniteReal(body.angularDamping) || !IsFiniteReal(body.density) ||
        !IsFiniteReal(body.mass) || !IsFiniteReal(body.inverseMass) ||
        !IsFiniteReal(body.momentOfInertia) || !IsFiniteReal(body.inverseMomentOfInertia) ||
        !IsFiniteVec(body.centerOfMass) || !IsFiniteVec(body.force) || !IsFiniteReal(body.torque)) {
        return false;
    }
    const Real cosine = body.transform.Rotation().Cos();
    const Real sine = body.transform.Rotation().Sin();
    const Real normSquared = cosine * cosine + sine * sine;
    if (std::fabs(normSquared - 1.0F) > kSnapshotRotationNormTolerance) {
        return false;
    }
    if (body.linearDamping < 0.0F || body.angularDamping < 0.0F || body.density <= 0.0F ||
        body.mass < 0.0F || body.inverseMass < 0.0F || body.momentOfInertia < 0.0F ||
        body.inverseMomentOfInertia < 0.0F) {
        return false;
    }
    if (body.type == BodyType::Dynamic &&
        (body.mass <= 0.0F || body.inverseMass <= 0.0F || body.momentOfInertia <= 0.0F ||
         body.inverseMomentOfInertia <= 0.0F)) {
        return false;
    }
    return true;
}

void WriteShapeSnapshot(detail::SnapshotWriter& writer, const Shape& shape) {
    writer.WriteU8(static_cast<std::uint8_t>(shape.type));
    switch (shape.type) {
    case ShapeType::Circle:
        writer.WriteReal(shape.circle.radius);
        break;
    case ShapeType::Box:
        writer.WriteReal(shape.box.halfWidth);
        writer.WriteReal(shape.box.halfHeight);
        break;
    case ShapeType::ConvexPolygon:
        writer.WriteU32(static_cast<std::uint32_t>(shape.polygon.vertexCount));
        for (std::size_t i = 0U; i < shape.polygon.vertexCount; ++i) {
            writer.WriteVec2(shape.polygon.vertices[i]);
        }
        break;
    }
}

bool ReadShapeSnapshot(detail::SnapshotReader& reader, Shape& shape) {
    std::uint8_t typeRaw = 0U;
    if (!reader.ReadU8(typeRaw) || typeRaw > static_cast<std::uint8_t>(ShapeType::ConvexPolygon)) {
        reader.Fail();
        return false;
    }
    const auto type = static_cast<ShapeType>(typeRaw);
    if (type == ShapeType::Circle) {
        Real radius = 0.0F;
        if (!reader.ReadReal(radius)) {
            return false;
        }
        const ShapeResult result = MakeCircle(radius);
        if (!result.Ok()) {
            reader.Fail();
            return false;
        }
        shape = result.shape;
        return true;
    }
    if (type == ShapeType::Box) {
        Real halfWidth = 0.0F;
        Real halfHeight = 0.0F;
        if (!reader.ReadReal(halfWidth) || !reader.ReadReal(halfHeight)) {
            return false;
        }
        const ShapeResult result = MakeBox(halfWidth, halfHeight);
        if (!result.Ok()) {
            reader.Fail();
            return false;
        }
        shape = result.shape;
        return true;
    }
    std::uint32_t count = 0U;
    if (!reader.ReadU32(count) || count < 3U || count > kMaxPolygonVertices) {
        reader.Fail();
        return false;
    }
    if (static_cast<std::uint64_t>(count) * 8ULL > reader.Remaining()) {
        reader.Fail();
        return false;
    }
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    for (std::uint32_t i = 0U; i < count; ++i) {
        if (!reader.ReadVec2(vertices[i])) {
            return false;
        }
    }
    const ShapeResult result =
        MakePolygon(std::span<const Vec2>(vertices.data(), static_cast<std::size_t>(count)));
    if (!result.Ok()) {
        reader.Fail();
        return false;
    }
    shape = result.shape;
    return true;
}

void WriteBodySnapshot(detail::SnapshotWriter& writer, const Body& body) {
    writer.WriteU64(body.id.Value());
    writer.WriteU8(static_cast<std::uint8_t>(body.type));
    writer.WriteU8(static_cast<std::uint8_t>(body.motionQuality));
    writer.WriteBool(body.isSensor);
    writer.WriteBool(body.awake);
    writer.WriteBool(body.active);
    if (!body.active) {
        // Free/recycled slots carry no observable body state. Writing only the
        // header keeps snapshots compact and avoids validating default-constructed
        // shapes and density values that never entered the simulation.
        return;
    }
    WriteShapeSnapshot(writer, body.shape);
    writer.WriteReal(body.material.friction);
    writer.WriteReal(body.material.restitution);
    writer.WriteReal(body.transform.Rotation().Cos());
    writer.WriteReal(body.transform.Rotation().Sin());
    writer.WriteVec2(body.transform.Translation());
    writer.WriteVec2(body.linearVelocity);
    writer.WriteReal(body.angularVelocity);
    writer.WriteReal(body.linearDamping);
    writer.WriteReal(body.angularDamping);
    writer.WriteReal(body.density);
    writer.WriteReal(body.mass);
    writer.WriteReal(body.inverseMass);
    writer.WriteReal(body.momentOfInertia);
    writer.WriteReal(body.inverseMomentOfInertia);
    writer.WriteVec2(body.centerOfMass);
    writer.WriteVec2(body.force);
    writer.WriteReal(body.torque);
    writer.WriteU32(body.filter.categoryBits);
    writer.WriteU32(body.filter.maskBits);
    writer.WriteI32(body.filter.groupIndex);
}

bool ReadBodySnapshot(detail::SnapshotReader& reader, Body& body, std::uint32_t slotIndex) {
    auto decodeHandle = [](std::uint64_t value) noexcept {
        return BodyId::FromParts(static_cast<std::uint32_t>(value & 0xFFFFFFFFULL),
                                 static_cast<std::uint32_t>(value >> 32U));
    };
    std::uint64_t idValue = 0ULL;
    std::uint8_t typeRaw = 0U;
    std::uint8_t qualityRaw = 0U;
    bool isSensor = false;
    bool awake = false;
    bool active = false;
    if (!reader.ReadU64(idValue) || !reader.ReadU8(typeRaw) || !reader.ReadU8(qualityRaw) ||
        !reader.ReadBool(isSensor) || !reader.ReadBool(awake) || !reader.ReadBool(active)) {
        return false;
    }
    if (typeRaw > static_cast<std::uint8_t>(BodyType::Kinematic) ||
        qualityRaw > static_cast<std::uint8_t>(MotionQuality::Continuous)) {
        reader.Fail();
        return false;
    }
    Body parsed{};
    parsed.id = decodeHandle(idValue);
    parsed.type = static_cast<BodyType>(typeRaw);
    parsed.motionQuality = static_cast<MotionQuality>(qualityRaw);
    parsed.isSensor = isSensor;
    parsed.awake = awake;
    parsed.active = active;
    if (!active) {
        body = parsed;
        return true;
    }
    if (!ReadShapeSnapshot(reader, parsed.shape)) {
        return false;
    }
    if (!reader.ReadReal(parsed.material.friction) ||
        !reader.ReadReal(parsed.material.restitution)) {
        return false;
    }
    Real cosine = 0.0F;
    Real sine = 0.0F;
    Vec2 translation{};
    if (!reader.ReadReal(cosine) || !reader.ReadReal(sine) || !reader.ReadVec2(translation) ||
        !reader.ReadVec2(parsed.linearVelocity) || !reader.ReadReal(parsed.angularVelocity) ||
        !reader.ReadReal(parsed.linearDamping) || !reader.ReadReal(parsed.angularDamping) ||
        !reader.ReadReal(parsed.density) || !reader.ReadReal(parsed.mass) ||
        !reader.ReadReal(parsed.inverseMass) || !reader.ReadReal(parsed.momentOfInertia) ||
        !reader.ReadReal(parsed.inverseMomentOfInertia) || !reader.ReadVec2(parsed.centerOfMass) ||
        !reader.ReadVec2(parsed.force) || !reader.ReadReal(parsed.torque) ||
        !reader.ReadU32(parsed.filter.categoryBits) || !reader.ReadU32(parsed.filter.maskBits) ||
        !reader.ReadI32(parsed.filter.groupIndex)) {
        return false;
    }
    parsed.transform = Transform2{Rot2::FromCosSin(cosine, sine), translation};
    if (!IsValidShape(parsed.shape) || !IsValidMaterial(parsed.material) ||
        !IsFiniteBodyState(parsed)) {
        reader.Fail();
        return false;
    }
    if (parsed.active) {
        if (!parsed.id.IsValid() || parsed.id.Index() != slotIndex) {
            reader.Fail();
            return false;
        }
    }
    body = parsed;
    return true;
}

void WriteJointSnapshot(detail::SnapshotWriter& writer, const JointRecord& joint) {
    writer.WriteU64(joint.id.Value());
    writer.WriteU64(joint.bodyA.Value());
    writer.WriteU64(joint.bodyB.Value());
    writer.WriteU8(static_cast<std::uint8_t>(joint.type));
    writer.WriteBool(joint.active);
    writer.WriteBool(joint.collideConnected);
    writer.WriteBool(joint.enableLimit);
    writer.WriteBool(joint.enableMotor);
    writer.WriteVec2(joint.localAnchorA);
    writer.WriteVec2(joint.localAnchorB);
    writer.WriteVec2(joint.localAxisA);
    writer.WriteReal(joint.length);
    writer.WriteReal(joint.referenceAngle);
    writer.WriteReal(joint.lower);
    writer.WriteReal(joint.upper);
    writer.WriteReal(joint.motorSpeed);
    writer.WriteReal(joint.maxMotorForceOrTorque);
    writer.WriteVec2(joint.rA);
    writer.WriteVec2(joint.rB);
    writer.WriteVec2(joint.worldAnchorA);
    writer.WriteVec2(joint.worldAnchorB);
    writer.WriteVec2(joint.axis);
    writer.WriteVec2(joint.perp);
    writer.WriteReal(joint.jointAngle);
    writer.WriteReal(joint.translation);
    writer.WriteReal(joint.massAxis);
    writer.WriteReal(joint.angularMass);
    writer.WriteReal(joint.invK11);
    writer.WriteReal(joint.invK12);
    writer.WriteReal(joint.invK22);
    writer.WriteI32(joint.limitState);
    writer.WriteReal(joint.distanceImpulse);
    writer.WriteVec2(joint.pointImpulse);
    writer.WriteReal(joint.perpImpulse);
    writer.WriteReal(joint.angularImpulse);
    writer.WriteReal(joint.motorImpulse);
    writer.WriteReal(joint.lowerImpulse);
    writer.WriteReal(joint.upperImpulse);
}

bool ReadJointSnapshot(detail::SnapshotReader& reader, JointRecord& joint) {
    auto decodeBody = [](std::uint64_t value) noexcept {
        return BodyId::FromParts(static_cast<std::uint32_t>(value & 0xFFFFFFFFULL),
                                 static_cast<std::uint32_t>(value >> 32U));
    };
    auto decodeJoint = [](std::uint64_t value) noexcept {
        return JointId::FromParts(static_cast<std::uint32_t>(value & 0xFFFFFFFFULL),
                                  static_cast<std::uint32_t>(value >> 32U));
    };
    std::uint64_t idValue = 0ULL;
    std::uint64_t bodyAValue = 0ULL;
    std::uint64_t bodyBValue = 0ULL;
    std::uint8_t typeRaw = 0U;
    if (!reader.ReadU64(idValue) || !reader.ReadU64(bodyAValue) || !reader.ReadU64(bodyBValue) ||
        !reader.ReadU8(typeRaw)) {
        return false;
    }
    if (typeRaw > static_cast<std::uint8_t>(JointType::Weld)) {
        reader.Fail();
        return false;
    }
    JointRecord parsed{};
    parsed.id = decodeJoint(idValue);
    parsed.bodyA = decodeBody(bodyAValue);
    parsed.bodyB = decodeBody(bodyBValue);
    parsed.type = static_cast<JointType>(typeRaw);
    if (!reader.ReadBool(parsed.active) || !reader.ReadBool(parsed.collideConnected) ||
        !reader.ReadBool(parsed.enableLimit) || !reader.ReadBool(parsed.enableMotor) ||
        !reader.ReadVec2(parsed.localAnchorA) || !reader.ReadVec2(parsed.localAnchorB) ||
        !reader.ReadVec2(parsed.localAxisA) || !reader.ReadReal(parsed.length) ||
        !reader.ReadReal(parsed.referenceAngle) || !reader.ReadReal(parsed.lower) ||
        !reader.ReadReal(parsed.upper) || !reader.ReadReal(parsed.motorSpeed) ||
        !reader.ReadReal(parsed.maxMotorForceOrTorque) || !reader.ReadVec2(parsed.rA) ||
        !reader.ReadVec2(parsed.rB) || !reader.ReadVec2(parsed.worldAnchorA) ||
        !reader.ReadVec2(parsed.worldAnchorB) || !reader.ReadVec2(parsed.axis) ||
        !reader.ReadVec2(parsed.perp) || !reader.ReadReal(parsed.jointAngle) ||
        !reader.ReadReal(parsed.translation) || !reader.ReadReal(parsed.massAxis) ||
        !reader.ReadReal(parsed.angularMass) || !reader.ReadReal(parsed.invK11) ||
        !reader.ReadReal(parsed.invK12) || !reader.ReadReal(parsed.invK22) ||
        !reader.ReadI32(parsed.limitState) || !reader.ReadReal(parsed.distanceImpulse) ||
        !reader.ReadVec2(parsed.pointImpulse) || !reader.ReadReal(parsed.perpImpulse) ||
        !reader.ReadReal(parsed.angularImpulse) || !reader.ReadReal(parsed.motorImpulse) ||
        !reader.ReadReal(parsed.lowerImpulse) || !reader.ReadReal(parsed.upperImpulse)) {
        return false;
    }
    if (parsed.limitState < -1 || parsed.limitState > 1) {
        reader.Fail();
        return false;
    }
    if (!IsFiniteVec(parsed.localAnchorA) || !IsFiniteVec(parsed.localAnchorB) ||
        !IsFiniteVec(parsed.localAxisA) || !IsFiniteReal(parsed.length) ||
        !IsFiniteReal(parsed.referenceAngle) || !IsFiniteReal(parsed.lower) ||
        !IsFiniteReal(parsed.upper) || !IsFiniteReal(parsed.motorSpeed) ||
        !IsFiniteReal(parsed.maxMotorForceOrTorque) || !IsFiniteVec(parsed.rA) ||
        !IsFiniteVec(parsed.rB) || !IsFiniteVec(parsed.worldAnchorA) ||
        !IsFiniteVec(parsed.worldAnchorB) || !IsFiniteVec(parsed.axis) ||
        !IsFiniteVec(parsed.perp) || !IsFiniteReal(parsed.jointAngle) ||
        !IsFiniteReal(parsed.translation) || !IsFiniteReal(parsed.massAxis) ||
        !IsFiniteReal(parsed.angularMass) || !IsFiniteReal(parsed.invK11) ||
        !IsFiniteReal(parsed.invK12) || !IsFiniteReal(parsed.invK22) ||
        !IsFiniteReal(parsed.distanceImpulse) || !IsFiniteVec(parsed.pointImpulse) ||
        !IsFiniteReal(parsed.perpImpulse) || !IsFiniteReal(parsed.angularImpulse) ||
        !IsFiniteReal(parsed.motorImpulse) || !IsFiniteReal(parsed.lowerImpulse) ||
        !IsFiniteReal(parsed.upperImpulse)) {
        reader.Fail();
        return false;
    }
    joint = parsed;
    return true;
}

} // namespace

World::World() : impl_(std::make_unique<Impl>()) {}

World::~World() = default;

World::World(World&&) noexcept = default;

World& World::operator=(World&&) noexcept = default;

bool World::SetGravity(const Vec2& gravity) noexcept {
    if (!IsFiniteVec(gravity)) {
        return false;
    }
    impl_->gravity = gravity;
    return true;
}

Vec2 World::Gravity() const noexcept {
    return impl_->gravity;
}

BodyResult World::AddBody(const BodyDef& def) {
    BodyResult result{};
    if (!IsValidShape(def.shape)) {
        result.error = BodyError::InvalidShape;
        return result;
    }
    if (!IsValidMaterial(def.material)) {
        result.error = BodyError::InvalidMaterial;
        return result;
    }
    if (!IsFiniteReal(def.density) || def.density <= 0.0F) {
        result.error = BodyError::InvalidDensity;
        return result;
    }
    if (!IsFiniteReal(def.linearDamping) || !IsFiniteReal(def.angularDamping) ||
        def.linearDamping < 0.0F || def.angularDamping < 0.0F) {
        result.error = BodyError::InvalidDamping;
        return result;
    }
    if (!IsFiniteTransform(def.transform)) {
        result.error = BodyError::InvalidTransform;
        return result;
    }
    if (!IsFiniteVec(def.linearVelocity) || !IsFiniteReal(def.angularVelocity)) {
        result.error = BodyError::InvalidVelocity;
        return result;
    }

    const MassPropertiesResult massResult = ComputeMassProperties(def.shape, def.density);
    if (!massResult.Ok()) {
        result.error = BodyError::InvalidShape;
        return result;
    }

    const BodyId id = impl_->handles.Acquire();
    if (!id.IsValid()) {
        result.error = BodyError::HandleExhausted;
        return result;
    }

    const std::size_t index = static_cast<std::size_t>(id.Index());
    impl_->ResizeBodySlots(index + 1U);

    Body body{};
    body.id = id;
    body.type = def.type;
    body.shape = def.shape;
    body.material = def.material;
    body.transform = def.transform;
    body.linearVelocity = def.linearVelocity;
    body.angularVelocity = def.angularVelocity;
    body.linearDamping = def.linearDamping;
    body.angularDamping = def.angularDamping;
    body.density = def.density;
    body.centerOfMass = massResult.properties.centroid;
    body.filter = def.filter;
    body.isSensor = def.isSensor;
    body.motionQuality = def.motionQuality;
    body.awake = def.type != BodyType::Static;
    if (def.type == BodyType::Dynamic) {
        body.mass = massResult.properties.mass;
        body.inverseMass = massResult.properties.inverseMass;
        body.momentOfInertia = massResult.properties.momentOfInertia;
        body.inverseMomentOfInertia = massResult.properties.inverseMomentOfInertia;
    }
    body.active = true;
    impl_->bodies[index] = body;
    impl_->pseudoLinear[index] = Vec2{};
    impl_->pseudoAngular[index] = 0.0F;
    impl_->sleepTimer[index] = 0.0F;
    impl_->islandAwake[index] = 0U;
    impl_->islandSlow[index] = 0U;
    impl_->islandTimer[index] = 0.0F;
    ++impl_->bodyCount;
    impl_->ReserveForCount(static_cast<std::size_t>(impl_->bodyCount));

    result.id = id;
    return result;
}

bool World::RemoveBody(BodyId id) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    impl_->RemoveJointsForBody(id, static_cast<std::uint32_t>(index));
    impl_->PurgeBodyFromCaches(id, static_cast<std::uint32_t>(index));
    Body& body = impl_->bodies[index];
    body.active = false;
    body.awake = false;
    (void)impl_->handles.Release(id);
    if (impl_->bodyCount > 0U) {
        --impl_->bodyCount;
    }
    impl_->sleepTimer[index] = 0.0F;
    impl_->RefreshJointViews();
    return true;
}

bool World::ContainsBody(BodyId id) const noexcept {
    return impl_->handles.IsAlive(id);
}

std::uint32_t World::BodyCount() const noexcept {
    return impl_->bodyCount;
}

const Body* World::GetBody(BodyId id) const noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return nullptr;
    }
    return &impl_->bodies[static_cast<std::size_t>(id.Index())];
}

bool World::SetTransform(BodyId id, const Transform2& transform) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteTransform(transform)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    body.transform = transform;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetLinearVelocity(BodyId id, const Vec2& velocity) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec(velocity)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (body.type == BodyType::Static) {
        return false;
    }
    body.linearVelocity = velocity;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetAngularVelocity(BodyId id, Real angularVelocity) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteReal(angularVelocity)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (body.type == BodyType::Static) {
        return false;
    }
    body.angularVelocity = angularVelocity;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetMaterial(BodyId id, const Material& material) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsValidMaterial(material)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    body.material = material;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetFilter(BodyId id, const CollisionFilter& filter) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    body.filter = filter;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetSensor(BodyId id, bool isSensor) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    body.isSensor = isSensor;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetMotionQuality(BodyId id, MotionQuality quality) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    body.motionQuality = quality;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::SetBodyAwake(BodyId id, bool awake) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    if (awake) {
        body.awake = true;
        impl_->sleepTimer[index] = 0.0F;
    } else {
        body.awake = false;
        body.linearVelocity = Vec2{};
        body.angularVelocity = 0.0F;
        body.force = Vec2{};
        body.torque = 0.0F;
        impl_->sleepTimer[index] = kTimeToSleep;
    }
    return true;
}

bool World::ApplyForce(BodyId id, const Vec2& force) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec(force)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.force += force;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::ApplyTorque(BodyId id, Real torque) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteReal(torque)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.torque += torque;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::ApplyLinearImpulse(BodyId id, const Vec2& impulse) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec(impulse)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.linearVelocity += impulse * body.inverseMass;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::ApplyAngularImpulse(BodyId id, Real impulse) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteReal(impulse)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.angularVelocity += impulse * body.inverseMomentOfInertia;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World::ApplyImpulseAtPoint(BodyId id, const Vec2& impulse, const Vec2& worldPoint) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec(impulse) || !IsFiniteVec(worldPoint)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    const Vec2 leverArm = worldPoint - WorldCenterOfMass(body);
    body.linearVelocity += impulse * body.inverseMass;
    body.angularVelocity += body.inverseMomentOfInertia * Cross(leverArm, impulse);
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

namespace {

[[nodiscard]] bool ValidateAnchors(const Vec2& localAnchorA, const Vec2& localAnchorB) noexcept {
    return IsFiniteVec(localAnchorA) && IsFiniteVec(localAnchorB);
}

[[nodiscard]] bool ValidateLimitRange(bool enableLimit, Real lower, Real upper) noexcept {
    if (!IsFiniteReal(lower) || !IsFiniteReal(upper)) {
        return false;
    }
    return !enableLimit || lower <= upper;
}

[[nodiscard]] bool ValidateMotor(bool enableMotor, Real speed, Real maxForceOrTorque) noexcept {
    if (!IsFiniteReal(speed) || !IsFiniteReal(maxForceOrTorque) || maxForceOrTorque < 0.0F) {
        return false;
    }
    return !enableMotor || maxForceOrTorque >= 0.0F;
}

} // namespace

JointResult World::AddDistanceJoint(const DistanceJointDef& def) {
    JointResult result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors(def.localAnchorA, def.localAnchorB) || !IsFiniteReal(def.length) ||
        def.length < kMinDistanceJointLength) {
        result.error = JointError::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = JointError::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    JointRecord record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = JointType::Distance;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.length = def.length;

    const Body& bodyA = impl_->bodies[static_cast<std::size_t>(def.bodyA.Index())];
    const Body& bodyB = impl_->bodies[static_cast<std::size_t>(def.bodyB.Index())];
    record.referenceAngle = RelativeRotationAngle(bodyA, bodyB);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    Real& timerA = impl_->sleepTimer[static_cast<std::size_t>(def.bodyA.Index())];
    Real& timerB = impl_->sleepTimer[static_cast<std::size_t>(def.bodyB.Index())];
    WakeDynamicBody(impl_->bodies[static_cast<std::size_t>(def.bodyA.Index())], timerA);
    WakeDynamicBody(impl_->bodies[static_cast<std::size_t>(def.bodyB.Index())], timerB);
    impl_->RefreshJointViews();

    result.id = id;
    return result;
}

JointResult World::AddRevoluteJoint(const RevoluteJointDef& def) {
    JointResult result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors(def.localAnchorA, def.localAnchorB) ||
        !ValidateLimitRange(def.enableLimit, def.lowerAngle, def.upperAngle) ||
        !ValidateMotor(def.enableMotor, def.motorSpeed, def.maxMotorTorque)) {
        result.error = JointError::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = JointError::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    JointRecord record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = JointType::Revolute;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.enableLimit = def.enableLimit;
    record.lower = def.lowerAngle;
    record.upper = def.upperAngle;
    record.enableMotor = def.enableMotor;
    record.motorSpeed = def.motorSpeed;
    record.maxMotorForceOrTorque = def.maxMotorTorque;

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    record.referenceAngle = RelativeRotationAngle(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();

    result.id = id;
    return result;
}

JointResult World::AddPrismaticJoint(const PrismaticJointDef& def) {
    JointResult result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors(def.localAnchorA, def.localAnchorB) || !IsFiniteVec(def.localAxisA) ||
        def.localAxisA.LengthSquared() < kMinJointAxisLength * kMinJointAxisLength ||
        !ValidateLimitRange(def.enableLimit, def.lowerTranslation, def.upperTranslation) ||
        !ValidateMotor(def.enableMotor, def.motorSpeed, def.maxMotorForce)) {
        result.error = JointError::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = JointError::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    JointRecord record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = JointType::Prismatic;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.localAxisA = def.localAxisA.NormalizedOrZero();
    record.enableLimit = def.enableLimit;
    record.lower = def.lowerTranslation;
    record.upper = def.upperTranslation;
    record.enableMotor = def.enableMotor;
    record.motorSpeed = def.motorSpeed;
    record.maxMotorForceOrTorque = def.maxMotorForce;

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    record.referenceAngle = RelativeRotationAngle(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();

    result.id = id;
    return result;
}

JointResult World::AddWeldJoint(const WeldJointDef& def) {
    JointResult result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors(def.localAnchorA, def.localAnchorB)) {
        result.error = JointError::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = JointError::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    JointRecord record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = JointType::Weld;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    record.referenceAngle = RelativeRotationAngle(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();

    result.id = id;
    return result;
}

bool World::RemoveJoint(JointId id) noexcept {
    if (!impl_->jointHandles.IsAlive(id)) {
        return false;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    JointRecord& joint = impl_->joints[slot];
    const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
    if (indexA < impl_->bodies.size() && impl_->handles.IsAlive(joint.bodyA)) {
        WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    }
    if (indexB < impl_->bodies.size() && impl_->handles.IsAlive(joint.bodyB)) {
        WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    }
    (void)impl_->jointHandles.Release(id);
    joint.active = false;
    if (impl_->jointCount > 0U) {
        --impl_->jointCount;
    }
    impl_->RefreshJointViews();
    return true;
}

bool World::ContainsJoint(JointId id) const noexcept {
    return impl_->jointHandles.IsAlive(id);
}

std::uint32_t World::JointCount() const noexcept {
    return impl_->jointCount;
}

const JointView* World::GetJoint(JointId id) const noexcept {
    impl_->RefreshJointViews();
    for (const JointView& view : impl_->jointViews) {
        if (view.id == id) {
            return &view;
        }
    }
    return nullptr;
}

std::span<const JointView> World::Joints() const noexcept {
    impl_->RefreshJointViews();
    return std::span<const JointView>(impl_->jointViews.data(), impl_->jointViews.size());
}

namespace {

void ComputePointBlock(const Body& bodyA, const Body& bodyB, const Vec2& rA, const Vec2& rB,
                       Real& invK11, Real& invK12, Real& invK22) noexcept {
    const Real k11 = bodyA.inverseMass + bodyB.inverseMass +
                     bodyA.inverseMomentOfInertia * rA.y * rA.y +
                     bodyB.inverseMomentOfInertia * rB.y * rB.y;
    const Real k12 =
        -bodyA.inverseMomentOfInertia * rA.x * rA.y - bodyB.inverseMomentOfInertia * rB.x * rB.y;
    const Real k22 = bodyA.inverseMass + bodyB.inverseMass +
                     bodyA.inverseMomentOfInertia * rA.x * rA.x +
                     bodyB.inverseMomentOfInertia * rB.x * rB.x;
    const Real det = k11 * k22 - k12 * k12;
    if (det <= 1.0e-20F) {
        invK11 = 0.0F;
        invK12 = 0.0F;
        invK22 = 0.0F;
        return;
    }
    const Real invDet = 1.0F / det;
    invK11 = k22 * invDet;
    invK12 = -k12 * invDet;
    invK22 = k11 * invDet;
}

void SolvePointConstraint(const Body& bodyA, const Body& bodyB, const JointRecord& joint,
                          const Vec2& bias, const Vec2& accumulated,
                          Vec2& newAccumulated) noexcept {
    const Vec2 cdot = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Vec2 rhs = bias - cdot;
    const Vec2 delta{joint.invK11 * rhs.x + joint.invK12 * rhs.y,
                     joint.invK12 * rhs.x + joint.invK22 * rhs.y};
    newAccumulated = accumulated + delta;
}

void PrepareJoint(JointRecord& joint, const Body& bodyA, const Body& bodyB) noexcept {
    joint.worldAnchorA = bodyA.transform.TransformPoint(joint.localAnchorA);
    joint.worldAnchorB = bodyB.transform.TransformPoint(joint.localAnchorB);
    joint.rA = joint.worldAnchorA - WorldCenterOfMass(bodyA);
    joint.rB = joint.worldAnchorB - WorldCenterOfMass(bodyB);
    joint.jointAngle = WrapAngle(RelativeRotationAngle(bodyA, bodyB) - joint.referenceAngle);
    joint.limitState = 0;

    if (joint.type == JointType::Distance) {
        const Vec2 delta = joint.worldAnchorB - joint.worldAnchorA;
        const Real distance = delta.Length();
        if (distance > kDirectionTolerance) {
            joint.axis = delta / distance;
        }
        const Real k =
            EffectiveMass(joint.rA, joint.axis, bodyA) + EffectiveMass(joint.rB, joint.axis, bodyB);
        joint.massAxis = k > 0.0F ? 1.0F / k : 0.0F;
        return;
    }

    if (joint.type == JointType::Revolute) {
        ComputePointBlock(bodyA, bodyB, joint.rA, joint.rB, joint.invK11, joint.invK12,
                          joint.invK22);
        const Real angularK = bodyA.inverseMomentOfInertia + bodyB.inverseMomentOfInertia;
        joint.angularMass = angularK > 0.0F ? 1.0F / angularK : 0.0F;
        if (!joint.enableLimit) {
            joint.lowerImpulse = 0.0F;
            joint.upperImpulse = 0.0F;
        } else {
            if (joint.jointAngle <= joint.lower) {
                joint.limitState = -1;
                joint.upperImpulse = 0.0F;
            } else if (joint.jointAngle >= joint.upper) {
                joint.limitState = 1;
                joint.lowerImpulse = 0.0F;
            } else {
                joint.lowerImpulse = 0.0F;
                joint.upperImpulse = 0.0F;
            }
        }
        if (!joint.enableMotor) {
            joint.motorImpulse = 0.0F;
        }
        return;
    }

    if (joint.type == JointType::Prismatic) {
        joint.axis = (bodyA.transform.Rotation() * joint.localAxisA).NormalizedOrZero();
        if (joint.axis.LengthSquared() <= 0.0F) {
            joint.axis = Vec2{1.0F, 0.0F};
        }
        joint.perp = Vec2{-joint.axis.y, joint.axis.x};
        joint.translation = Dot(joint.worldAnchorB - joint.worldAnchorA, joint.axis);

        const Real crossPerpA = Cross(joint.rA, joint.perp);
        const Real crossPerpB = Cross(joint.rB, joint.perp);
        const Real k11 = bodyA.inverseMass + bodyB.inverseMass +
                         bodyA.inverseMomentOfInertia * crossPerpA * crossPerpA +
                         bodyB.inverseMomentOfInertia * crossPerpB * crossPerpB;
        const Real k12 =
            bodyA.inverseMomentOfInertia * crossPerpA + bodyB.inverseMomentOfInertia * crossPerpB;
        const Real k22 = bodyA.inverseMomentOfInertia + bodyB.inverseMomentOfInertia;
        const Real det = k11 * k22 - k12 * k12;
        if (det > 1.0e-20F) {
            const Real invDet = 1.0F / det;
            joint.invK11 = k22 * invDet;
            joint.invK12 = -k12 * invDet;
            joint.invK22 = k11 * invDet;
        } else {
            joint.invK11 = 0.0F;
            joint.invK12 = 0.0F;
            joint.invK22 = 0.0F;
        }
        const Real crossAxisA = Cross(joint.rA, joint.axis);
        const Real crossAxisB = Cross(joint.rB, joint.axis);
        const Real kAxis = bodyA.inverseMass + bodyB.inverseMass +
                           bodyA.inverseMomentOfInertia * crossAxisA * crossAxisA +
                           bodyB.inverseMomentOfInertia * crossAxisB * crossAxisB;
        joint.massAxis = kAxis > 0.0F ? 1.0F / kAxis : 0.0F;
        joint.angularMass = k22 > 0.0F ? 1.0F / k22 : 0.0F;

        if (!joint.enableLimit) {
            joint.limitState = 0;
            joint.lowerImpulse = 0.0F;
            joint.upperImpulse = 0.0F;
        } else if (joint.translation <= joint.lower) {
            joint.limitState = -1;
            joint.upperImpulse = 0.0F;
        } else if (joint.translation >= joint.upper) {
            joint.limitState = 1;
            joint.lowerImpulse = 0.0F;
        } else {
            joint.limitState = 0;
            joint.lowerImpulse = 0.0F;
            joint.upperImpulse = 0.0F;
        }
        if (!joint.enableMotor) {
            joint.motorImpulse = 0.0F;
        }
        return;
    }

    // Weld joint.
    ComputePointBlock(bodyA, bodyB, joint.rA, joint.rB, joint.invK11, joint.invK12, joint.invK22);
    const Real angularK = bodyA.inverseMomentOfInertia + bodyB.inverseMomentOfInertia;
    joint.angularMass = angularK > 0.0F ? 1.0F / angularK : 0.0F;
    joint.lowerImpulse = 0.0F;
    joint.upperImpulse = 0.0F;
    joint.motorImpulse = 0.0F;
}

void WarmStartJoint(const JointRecord& joint, Body& bodyA, Body& bodyB) noexcept {
    if (joint.type == JointType::Distance) {
        const Vec2 impulse = joint.axis * joint.distanceImpulse;
        ApplyImpulseToBody(bodyB, joint.rB, impulse);
        ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        return;
    }
    if (joint.type == JointType::Revolute) {
        ApplyImpulseToBody(bodyB, joint.rB, joint.pointImpulse);
        ApplyImpulseToBody(bodyA, joint.rA, -joint.pointImpulse);
        Real angular = joint.motorImpulse;
        if (joint.limitState == -1) {
            angular += joint.lowerImpulse;
        } else if (joint.limitState == 1) {
            angular += joint.upperImpulse;
        }
        ApplyAngularImpulseToBody(bodyB, angular);
        ApplyAngularImpulseToBody(bodyA, -angular);
        return;
    }
    if (joint.type == JointType::Prismatic) {
        Real axial = joint.motorImpulse;
        if (joint.limitState == -1) {
            axial += joint.lowerImpulse;
        } else if (joint.limitState == 1) {
            axial += joint.upperImpulse;
        }
        const Vec2 impulse = joint.perp * joint.perpImpulse + joint.axis * axial;
        ApplyImpulseToBody(bodyB, joint.rB, impulse);
        ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        ApplyAngularImpulseToBody(bodyB, joint.angularImpulse);
        ApplyAngularImpulseToBody(bodyA, -joint.angularImpulse);
        return;
    }
    ApplyImpulseToBody(bodyB, joint.rB, joint.pointImpulse);
    ApplyImpulseToBody(bodyA, joint.rA, -joint.pointImpulse);
    ApplyAngularImpulseToBody(bodyB, joint.angularImpulse);
    ApplyAngularImpulseToBody(bodyA, -joint.angularImpulse);
}

void SolveDistanceJoint(JointRecord& joint, Body& bodyA, Body& bodyB, Real dt) noexcept {
    if (joint.massAxis <= 0.0F) {
        return;
    }
    const Real error = (joint.worldAnchorB - joint.worldAnchorA).Length() - joint.length;
    const Real bias = -ClampSymmetric(kJointBaumgarte * error / dt, kJointLinearCorrectionLimit);
    const Vec2 cdot = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Real delta = (bias - Dot(cdot, joint.axis)) * joint.massAxis;
    joint.distanceImpulse += delta;
    const Vec2 impulse = joint.axis * delta;
    ApplyImpulseToBody(bodyB, joint.rB, impulse);
    ApplyImpulseToBody(bodyA, joint.rA, -impulse);
}

void SolveRevoluteJoint(JointRecord& joint, Body& bodyA, Body& bodyB, Real dt) noexcept {
    // Point-to-point constraint.
    const Vec2 anchorError = joint.worldAnchorB - joint.worldAnchorA;
    const Vec2 pointBias =
        -ClampMagnitude(anchorError * (kJointBaumgarte / dt), kJointLinearCorrectionLimit);
    Vec2 newPointImpulse{};
    SolvePointConstraint(bodyA, bodyB, joint, pointBias, joint.pointImpulse, newPointImpulse);
    const Vec2 pointDelta = newPointImpulse - joint.pointImpulse;
    joint.pointImpulse = newPointImpulse;
    ApplyImpulseToBody(bodyB, joint.rB, pointDelta);
    ApplyImpulseToBody(bodyA, joint.rA, -pointDelta);

    const Real relativeAngularVelocity = bodyB.angularVelocity - bodyA.angularVelocity;
    if (joint.angularMass > 0.0F) {
        if (joint.enableMotor && joint.maxMotorForceOrTorque > 0.0F) {
            const Real target = joint.motorSpeed;
            Real delta = (target - relativeAngularVelocity) * joint.angularMass;
            const Real maxImpulse = joint.maxMotorForceOrTorque * dt;
            const Real newImpulse = std::clamp(joint.motorImpulse + delta, -maxImpulse, maxImpulse);
            delta = newImpulse - joint.motorImpulse;
            joint.motorImpulse = newImpulse;
            ApplyAngularImpulseToBody(bodyB, delta);
            ApplyAngularImpulseToBody(bodyA, -delta);
        }

        if (joint.enableLimit) {
            const Real wRel = bodyB.angularVelocity - bodyA.angularVelocity;
            if (joint.limitState == -1) {
                Real bias = kJointBaumgarte * (joint.lower - joint.jointAngle) / dt;
                bias = ClampSymmetric(bias, kJointAngularCorrectionLimit);
                Real delta = (bias - wRel) * joint.angularMass;
                const Real newImpulse = std::max(0.0F, joint.lowerImpulse + delta);
                delta = newImpulse - joint.lowerImpulse;
                joint.lowerImpulse = newImpulse;
                ApplyAngularImpulseToBody(bodyB, delta);
                ApplyAngularImpulseToBody(bodyA, -delta);
            } else if (joint.limitState == 1) {
                Real bias = -kJointBaumgarte * (joint.jointAngle - joint.upper) / dt;
                bias = ClampSymmetric(bias, kJointAngularCorrectionLimit);
                Real delta = (bias - wRel) * joint.angularMass;
                const Real newImpulse = std::min(0.0F, joint.upperImpulse + delta);
                delta = newImpulse - joint.upperImpulse;
                joint.upperImpulse = newImpulse;
                ApplyAngularImpulseToBody(bodyB, delta);
                ApplyAngularImpulseToBody(bodyA, -delta);
            }
        }
    }
}

void SolvePrismaticJoint(JointRecord& joint, Body& bodyA, Body& bodyB, Real dt) noexcept {
    // Axial motor and limits.
    if (joint.massAxis > 0.0F) {
        if (joint.enableMotor && joint.maxMotorForceOrTorque > 0.0F) {
            const Vec2 cdot = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
            const Real axialVelocity = Dot(cdot, joint.axis);
            Real delta = (joint.motorSpeed - axialVelocity) * joint.massAxis;
            const Real maxImpulse = joint.maxMotorForceOrTorque * dt;
            const Real newImpulse = std::clamp(joint.motorImpulse + delta, -maxImpulse, maxImpulse);
            delta = newImpulse - joint.motorImpulse;
            joint.motorImpulse = newImpulse;
            const Vec2 impulse = joint.axis * delta;
            ApplyImpulseToBody(bodyB, joint.rB, impulse);
            ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        }

        if (joint.enableLimit) {
            const Vec2 cdot = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
            const Real axialVelocity = Dot(cdot, joint.axis);
            if (joint.limitState == -1) {
                Real bias = kJointBaumgarte * (joint.lower - joint.translation) / dt;
                bias = ClampSymmetric(bias, kJointLinearCorrectionLimit);
                Real delta = (bias - axialVelocity) * joint.massAxis;
                const Real newImpulse = std::max(0.0F, joint.lowerImpulse + delta);
                delta = newImpulse - joint.lowerImpulse;
                joint.lowerImpulse = newImpulse;
                const Vec2 impulse = joint.axis * delta;
                ApplyImpulseToBody(bodyB, joint.rB, impulse);
                ApplyImpulseToBody(bodyA, joint.rA, -impulse);
            } else if (joint.limitState == 1) {
                Real bias = -kJointBaumgarte * (joint.translation - joint.upper) / dt;
                bias = ClampSymmetric(bias, kJointLinearCorrectionLimit);
                Real delta = (bias - axialVelocity) * joint.massAxis;
                const Real newImpulse = std::min(0.0F, joint.upperImpulse + delta);
                delta = newImpulse - joint.upperImpulse;
                joint.upperImpulse = newImpulse;
                const Vec2 impulse = joint.axis * delta;
                ApplyImpulseToBody(bodyB, joint.rB, impulse);
                ApplyImpulseToBody(bodyA, joint.rA, -impulse);
            }
        }
    }

    // Perpendicular translation and relative angle equality block.
    const Vec2 anchorDelta = joint.worldAnchorB - joint.worldAnchorA;
    const Real perpError = Dot(anchorDelta, joint.perp);
    const Vec2 cdot = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Real currentAngularVelocity = bodyB.angularVelocity - bodyA.angularVelocity;
    const Vec2 rhs{
        ClampSymmetric(-kJointBaumgarte * perpError / dt, kJointLinearCorrectionLimit) -
            Dot(cdot, joint.perp),
        ClampSymmetric(-kJointBaumgarte * joint.jointAngle / dt, kJointAngularCorrectionLimit) -
            currentAngularVelocity};
    const Real deltaPerp = joint.invK11 * rhs.x + joint.invK12 * rhs.y;
    const Real deltaAngular = joint.invK12 * rhs.x + joint.invK22 * rhs.y;
    joint.perpImpulse += deltaPerp;
    joint.angularImpulse += deltaAngular;
    const Vec2 linearImpulse = joint.perp * deltaPerp;
    ApplyImpulseToBody(bodyB, joint.rB, linearImpulse);
    ApplyImpulseToBody(bodyA, joint.rA, -linearImpulse);
    ApplyAngularImpulseToBody(bodyB, deltaAngular);
    ApplyAngularImpulseToBody(bodyA, -deltaAngular);
}

void SolveWeldJoint(JointRecord& joint, Body& bodyA, Body& bodyB, Real dt) noexcept {
    const Vec2 anchorError = joint.worldAnchorB - joint.worldAnchorA;
    const Vec2 pointBias =
        -ClampMagnitude(anchorError * (kJointBaumgarte / dt), kJointLinearCorrectionLimit);
    Vec2 newPointImpulse{};
    SolvePointConstraint(bodyA, bodyB, joint, pointBias, joint.pointImpulse, newPointImpulse);
    const Vec2 pointDelta = newPointImpulse - joint.pointImpulse;
    joint.pointImpulse = newPointImpulse;
    ApplyImpulseToBody(bodyB, joint.rB, pointDelta);
    ApplyImpulseToBody(bodyA, joint.rA, -pointDelta);

    if (joint.angularMass > 0.0F) {
        const Real bias =
            ClampSymmetric(-kJointBaumgarte * joint.jointAngle / dt, kJointAngularCorrectionLimit);
        const Real wRel = bodyB.angularVelocity - bodyA.angularVelocity;
        const Real delta = (bias - wRel) * joint.angularMass;
        joint.angularImpulse += delta;
        ApplyAngularImpulseToBody(bodyB, delta);
        ApplyAngularImpulseToBody(bodyA, -delta);
    }
}

void SolveJointVelocity(JointRecord& joint, Body& bodyA, Body& bodyB, Real dt) noexcept {
    switch (joint.type) {
    case JointType::Distance:
        SolveDistanceJoint(joint, bodyA, bodyB, dt);
        return;
    case JointType::Revolute:
        SolveRevoluteJoint(joint, bodyA, bodyB, dt);
        return;
    case JointType::Prismatic:
        SolvePrismaticJoint(joint, bodyA, bodyB, dt);
        return;
    case JointType::Weld:
        SolveWeldJoint(joint, bodyA, bodyB, dt);
        return;
    }
}

[[nodiscard]] bool JointIsActive(const JointRecord&, const Body& bodyA,
                                 const Body& bodyB) noexcept {
    return (IsDynamic(bodyA) && bodyA.awake) || (IsDynamic(bodyB) && bodyB.awake);
}

} // namespace

namespace {
constexpr Real kSleepTimerTolerance = 1.0e-4F;
constexpr std::uint32_t kInvalidIndex = std::numeric_limits<std::uint32_t>::max();
} // namespace

bool World::Step(Real fixedDt) noexcept {
    if (!IsFiniteReal(fixedDt) || fixedDt <= 0.0F) {
        return false;
    }

    Impl& world = *impl_;
    world.stats = WorldStats{};
    world.stats.bodyCount = world.bodyCount;
    world.contacts.clear();
    world.constraints.clear();
    world.currentCache.clear();
    world.events.clear();
    world.currentTouching.clear();

    bool anyAwakeDynamic = false;
    bool anySleepingDynamic = false;
    bool anyKinematic = false;
    for (const Body& body : world.bodies) {
        if (!body.active) {
            continue;
        }
        if (IsDynamic(body)) {
            if (body.awake) {
                anyAwakeDynamic = true;
            } else {
                anySleepingDynamic = true;
            }
        } else if (body.type == BodyType::Kinematic) {
            anyKinematic = true;
        }
    }

    if (!anyAwakeDynamic && !anyKinematic && anySleepingDynamic) {
        for (const Body& body : world.bodies) {
            if (!body.active) {
                continue;
            }
            if (IsDynamic(body)) {
                if (body.awake) {
                    ++world.stats.awakeBodies;
                } else {
                    ++world.stats.sleepingBodies;
                }
            } else if (body.type == BodyType::Kinematic) {
                ++world.stats.awakeBodies;
            }
        }
        return true;
    }

    std::fill(world.pseudoLinear.begin(), world.pseudoLinear.end(), Vec2{});
    std::fill(world.pseudoAngular.begin(), world.pseudoAngular.end(), 0.0F);

    const auto applyForceIntegration = [&world, fixedDt](Body& body) noexcept {
        const Vec2 acceleration = world.gravity + body.force * body.inverseMass;
        body.linearVelocity += acceleration * fixedDt;
        body.angularVelocity += body.torque * body.inverseMomentOfInertia * fixedDt;
        body.linearVelocity = body.linearVelocity / (1.0F + body.linearDamping * fixedDt);
        body.angularVelocity = body.angularVelocity / (1.0F + body.angularDamping * fixedDt);
    };

    // Snapshot awake state so bodies woken later in the step still receive
    // this step's external forces exactly once.
    for (std::size_t i = 0U; i < world.bodies.size(); ++i) {
        const Body& body = world.bodies[i];
        world.wasAwake[i] = (body.active && IsDynamic(body) && body.awake) ? 1U : 0U;
    }

    // Integrate external forces into velocities. Positions are integrated after
    // the velocity solver so contact and joint impulses act before bodies move.
    for (Body& body : world.bodies) {
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        applyForceIntegration(body);
    }

    // Rebuild broadphase proxies from current transforms.
    world.broadphase.Clear();
    for (std::size_t i = 0U; i < world.bodies.size(); ++i) {
        const Body& body = world.bodies[i];
        if (!body.active) {
            continue;
        }
        const AABB2 aabb = detail::ComputeWorldAabbTrusted(body.shape, body.transform);
        (void)world.broadphase.AddProxy(static_cast<std::uint32_t>(i), aabb);
    }
    world.broadphase.ComputePairs(world.pairs);
    world.stats.broadphasePairs = static_cast<std::uint32_t>(world.pairs.size());

    // Joints that disable collision between their endpoint bodies.
    world.blockedPairs.clear();
    for (const JointRecord& joint : world.joints) {
        if (!joint.active || joint.collideConnected) {
            continue;
        }
        const std::uint32_t indexA = joint.bodyA.Index();
        const std::uint32_t indexB = joint.bodyB.Index();
        world.blockedPairs.push_back(PairKey{std::min(indexA, indexB), std::max(indexA, indexB)});
    }
    std::sort(world.blockedPairs.begin(), world.blockedPairs.end());
    world.blockedPairs.erase(std::unique(world.blockedPairs.begin(), world.blockedPairs.end()),
                             world.blockedPairs.end());

    // Moving kinematic bodies wake dynamic bodies attached to them by joints.
    for (const JointRecord& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
        const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
        if (indexA >= world.bodies.size() || indexB >= world.bodies.size()) {
            continue;
        }
        Body& bodyA = world.bodies[indexA];
        Body& bodyB = world.bodies[indexB];
        if (!bodyA.active || !bodyB.active) {
            continue;
        }
        if (IsDynamic(bodyA) && !bodyA.awake && IsMovingKinematic(bodyB)) {
            WakeDynamicBody(bodyA, world.sleepTimer[indexA]);
        }
        if (IsDynamic(bodyB) && !bodyB.awake && IsMovingKinematic(bodyA)) {
            WakeDynamicBody(bodyB, world.sleepTimer[indexB]);
        }
    }

    // Narrowphase: filtering, sensor classification and contact constraints.
    for (const PairKey& pair : world.pairs) {
        const std::size_t indexA = static_cast<std::size_t>(pair.first);
        const std::size_t indexB = static_cast<std::size_t>(pair.second);
        Body& bodyA = world.bodies[indexA];
        Body& bodyB = world.bodies[indexB];
        if (!bodyA.active || !bodyB.active) {
            continue;
        }
        if (bodyA.type == BodyType::Static && bodyB.type == BodyType::Static) {
            continue;
        }
        if (!ShouldCollide(bodyA.filter, bodyB.filter)) {
            continue;
        }
        if (std::binary_search(world.blockedPairs.begin(), world.blockedPairs.end(), pair)) {
            continue;
        }
        ++world.stats.narrowphasePairs;

        const ContactManifold manifold =
            detail::CollideTrusted(bodyA.shape, bodyA.transform, bodyB.shape, bodyB.transform);
        if (!manifold.IsTouching()) {
            continue;
        }

        const bool isSensor = bodyA.isSensor || bodyB.isSensor;
        if (!isSensor) {
            world.contacts.push_back(ContactView{bodyA.id, bodyB.id, manifold});
        }
        world.currentTouching.push_back(TouchingPair{pair.first, pair.second, isSensor});

        if (IsDynamic(bodyA) && !bodyA.awake) {
            const bool waker = IsDynamic(bodyB) ? bodyB.awake : IsMovingKinematic(bodyB);
            if (waker) {
                WakeDynamicBody(bodyA, world.sleepTimer[indexA]);
            }
        }
        if (IsDynamic(bodyB) && !bodyB.awake) {
            const bool waker = IsDynamic(bodyA) ? bodyA.awake : IsMovingKinematic(bodyA);
            if (waker) {
                WakeDynamicBody(bodyB, world.sleepTimer[indexB]);
            }
        }

        if (isSensor) {
            continue;
        }

        ContactConstraint constraint{};
        constraint.indexA = pair.first;
        constraint.indexB = pair.second;
        constraint.idAValue = bodyA.id.Value();
        constraint.idBValue = bodyB.id.Value();
        constraint.normal = manifold.normal;
        constraint.tangent = Vec2{-manifold.normal.y, manifold.normal.x};
        constraint.friction = MixFriction(bodyA.material, bodyB.material);
        constraint.restitution = MixRestitution(bodyA.material, bodyB.material);
        constraint.pointCount = manifold.pointCount;

        const Vec2 comA = WorldCenterOfMass(bodyA);
        const Vec2 comB = WorldCenterOfMass(bodyB);
        for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
            const ContactPoint& source = manifold.points[i];
            PointConstraint& point = constraint.points[i];
            point.position = source.position;
            point.localPointA = bodyA.transform.InverseTransformPoint(source.position);
            point.localPointB = bodyB.transform.InverseTransformPoint(source.position);
            point.penetration = source.penetration;
            constraint.rA[i] = source.position - comA;
            constraint.rB[i] = source.position - comB;
            const Real normalK = EffectiveMass(constraint.rA[i], constraint.normal, bodyA) +
                                 EffectiveMass(constraint.rB[i], constraint.normal, bodyB);
            const Real tangentK = EffectiveMass(constraint.rA[i], constraint.tangent, bodyA) +
                                  EffectiveMass(constraint.rB[i], constraint.tangent, bodyB);
            point.normalMass = normalK > 0.0F ? 1.0F / normalK : 0.0F;
            point.tangentMass = tangentK > 0.0F ? 1.0F / tangentK : 0.0F;

            const Vec2 relativeVelocity =
                PointVelocity(bodyB, constraint.rB[i]) - PointVelocity(bodyA, constraint.rA[i]);
            const Real normalVelocity = Dot(relativeVelocity, constraint.normal);
            point.restitutionBias = normalVelocity < -kRestitutionVelocityThreshold
                                        ? -constraint.restitution * normalVelocity
                                        : 0.0F;

            const CacheEntry* cached =
                FindCacheEntry(world.previousCache, constraint.idAValue, constraint.idBValue,
                               point.localPointA, point.localPointB);
            if (cached != nullptr) {
                point.normalImpulse = cached->normalImpulse;
                point.tangentImpulse = cached->tangentImpulse;
            }
        }
        world.constraints.push_back(constraint);
        world.stats.contactConstraints += manifold.pointCount;
    }

    // Deterministic contact begin/end events in ascending pair order.
    {
        std::size_t previousIndex = 0U;
        std::size_t currentIndex = 0U;
        const auto emit = [&world](ContactEventType type, const TouchingPair& pair) {
            if (pair.indexA >= world.bodies.size() || pair.indexB >= world.bodies.size()) {
                return;
            }
            const Body& bodyA = world.bodies[pair.indexA];
            const Body& bodyB = world.bodies[pair.indexB];
            if (!bodyA.active || !bodyB.active) {
                return;
            }
            world.events.push_back(ContactEvent{type, bodyA.id, bodyB.id, pair.isSensor});
        };
        while (previousIndex < world.previousTouching.size() ||
               currentIndex < world.currentTouching.size()) {
            if (currentIndex >= world.currentTouching.size()) {
                emit(ContactEventType::End, world.previousTouching[previousIndex]);
                ++previousIndex;
                continue;
            }
            if (previousIndex >= world.previousTouching.size()) {
                emit(ContactEventType::Begin, world.currentTouching[currentIndex]);
                ++currentIndex;
                continue;
            }
            const TouchingPair& previous = world.previousTouching[previousIndex];
            const TouchingPair& current = world.currentTouching[currentIndex];
            if (PairLess(previous, current)) {
                emit(ContactEventType::End, previous);
                ++previousIndex;
            } else if (PairLess(current, previous)) {
                emit(ContactEventType::Begin, current);
                ++currentIndex;
            } else {
                ++previousIndex;
                ++currentIndex;
            }
        }
        world.previousTouching.swap(world.currentTouching);
        world.currentTouching.clear();
    }

    // Build dynamic-body islands from non-sensor contacts and joints.
    const std::size_t slotCount = world.bodies.size();
    std::fill(world.parent.begin(), world.parent.end(), kInvalidIndex);
    std::fill(world.islandAwake.begin(), world.islandAwake.end(), 0U);
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body& body = world.bodies[i];
        if (body.active && IsDynamic(body)) {
            world.parent[i] = static_cast<std::uint32_t>(i);
        }
    }
    const auto findRoot = [&world](std::uint32_t index) noexcept {
        std::uint32_t root = index;
        while (world.parent[root] != root) {
            root = world.parent[root];
        }
        std::uint32_t cursor = index;
        while (world.parent[cursor] != root) {
            const std::uint32_t next = world.parent[cursor];
            world.parent[cursor] = root;
            cursor = next;
        }
        return root;
    };
    const auto unite = [&world, &findRoot](std::uint32_t a, std::uint32_t b) noexcept {
        if (world.parent[a] == kInvalidIndex || world.parent[b] == kInvalidIndex) {
            return;
        }
        const std::uint32_t rootA = findRoot(a);
        const std::uint32_t rootB = findRoot(b);
        if (rootA == rootB) {
            return;
        }
        if (rootA < rootB) {
            world.parent[rootB] = rootA;
        } else {
            world.parent[rootA] = rootB;
        }
    };

    for (const ContactConstraint& constraint : world.constraints) {
        unite(constraint.indexA, constraint.indexB);
    }
    for (const JointRecord& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        unite(joint.bodyA.Index(), joint.bodyB.Index());
    }

    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body)) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        if (body.awake) {
            world.islandAwake[root] = 1U;
        }
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body)) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        if (world.islandAwake[root] != 0U && !body.awake) {
            WakeDynamicBody(body, world.sleepTimer[i]);
        }
    }

    // Bodies woken by this step's contacts or island propagation were skipped
    // by the earlier force integration pass.
    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake || world.wasAwake[i] != 0U) {
            continue;
        }
        applyForceIntegration(body);
    }

    const auto contactActive = [&world](const ContactConstraint& constraint) noexcept {
        const Body& bodyA = world.bodies[constraint.indexA];
        const Body& bodyB = world.bodies[constraint.indexB];
        return (IsDynamic(bodyA) && bodyA.awake) || (IsDynamic(bodyB) && bodyB.awake);
    };
    const auto jointActive = [&world](const JointRecord& joint) noexcept {
        const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
        const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
        if (indexA >= world.bodies.size() || indexB >= world.bodies.size()) {
            return false;
        }
        return JointIsActive(joint, world.bodies[indexA], world.bodies[indexB]);
    };

    const auto applyConstraintImpulse = [&world](const ContactConstraint& constraint,
                                                 std::uint8_t pointIndex,
                                                 const Vec2& impulse) noexcept {
        Body& bodyA = world.bodies[constraint.indexA];
        Body& bodyB = world.bodies[constraint.indexB];
        ApplyImpulseToBody(bodyB, constraint.rB[pointIndex], impulse);
        ApplyImpulseToBody(bodyA, constraint.rA[pointIndex], -impulse);
    };
    const auto applyPseudoImpulse = [&world](const ContactConstraint& constraint,
                                             std::uint8_t pointIndex,
                                             const Vec2& impulse) noexcept {
        Body& bodyA = world.bodies[constraint.indexA];
        Body& bodyB = world.bodies[constraint.indexB];
        ApplyPseudoImpulseToVelocity(bodyB, constraint.rB[pointIndex], impulse,
                                     world.pseudoLinear[constraint.indexB],
                                     world.pseudoAngular[constraint.indexB]);
        ApplyPseudoImpulseToVelocity(bodyA, constraint.rA[pointIndex], -impulse,
                                     world.pseudoLinear[constraint.indexA],
                                     world.pseudoAngular[constraint.indexA]);
    };

    bool anyActiveConstraint = false;
    std::uint32_t solvedContactConstraints = 0U;
    for (const ContactConstraint& constraint : world.constraints) {
        if (contactActive(constraint)) {
            anyActiveConstraint = true;
            solvedContactConstraints += constraint.pointCount;
        }
    }
    bool anyActiveJoint = false;
    for (JointRecord& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        if (!jointActive(joint)) {
            continue;
        }
        anyActiveJoint = true;
        const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
        const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
        PrepareJoint(joint, world.bodies[indexA], world.bodies[indexB]);
    }

    std::uint32_t solverIterations = 0U;
    if (anyActiveConstraint || anyActiveJoint) {
        for (ContactConstraint& constraint : world.constraints) {
            if (!contactActive(constraint)) {
                continue;
            }
            for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                const PointConstraint& point = constraint.points[i];
                const Vec2 impulse = constraint.normal * point.normalImpulse +
                                     constraint.tangent * point.tangentImpulse;
                applyConstraintImpulse(constraint, i, impulse);
            }
        }
        for (JointRecord& joint : world.joints) {
            if (!joint.active || !jointActive(joint)) {
                continue;
            }
            const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
            const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
            WarmStartJoint(joint, world.bodies[indexA], world.bodies[indexB]);
        }

        for (int iteration = 0; iteration < kVelocityIterations; ++iteration) {
            for (ContactConstraint& constraint : world.constraints) {
                if (!contactActive(constraint)) {
                    continue;
                }
                Body& bodyA = world.bodies[constraint.indexA];
                Body& bodyB = world.bodies[constraint.indexB];
                for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                    PointConstraint& point = constraint.points[i];
                    if (point.normalMass <= 0.0F && point.tangentMass <= 0.0F) {
                        continue;
                    }
                    Vec2 relativeVelocity = PointVelocity(bodyB, constraint.rB[i]) -
                                            PointVelocity(bodyA, constraint.rA[i]);
                    const Real normalVelocity = Dot(relativeVelocity, constraint.normal);
                    const Real normalDelta =
                        (point.restitutionBias - normalVelocity) * point.normalMass;
                    const Real newNormalImpulse = std::max(0.0F, point.normalImpulse + normalDelta);
                    const Real appliedNormal = newNormalImpulse - point.normalImpulse;
                    point.normalImpulse = newNormalImpulse;
                    applyConstraintImpulse(constraint, i, constraint.normal * appliedNormal);

                    relativeVelocity = PointVelocity(bodyB, constraint.rB[i]) -
                                       PointVelocity(bodyA, constraint.rA[i]);
                    const Real tangentVelocity = Dot(relativeVelocity, constraint.tangent);
                    const Real tangentDelta = -tangentVelocity * point.tangentMass;
                    const Real maxFriction = constraint.friction * point.normalImpulse;
                    const Real newTangentImpulse =
                        std::clamp(point.tangentImpulse + tangentDelta, -maxFriction, maxFriction);
                    const Real appliedTangent = newTangentImpulse - point.tangentImpulse;
                    point.tangentImpulse = newTangentImpulse;
                    applyConstraintImpulse(constraint, i, constraint.tangent * appliedTangent);
                }
            }
            for (JointRecord& joint : world.joints) {
                if (!joint.active || !jointActive(joint)) {
                    continue;
                }
                Body& bodyA = world.bodies[static_cast<std::size_t>(joint.bodyA.Index())];
                Body& bodyB = world.bodies[static_cast<std::size_t>(joint.bodyB.Index())];
                SolveJointVelocity(joint, bodyA, bodyB, fixedDt);
            }
            ++solverIterations;
        }
    }

    // Semi-implicit Euler position integration with solved velocities.
    // If continuous collision predicts any impact, every moving body (awake
    // dynamic and kinematic) advances only to the earliest swept impact
    // fraction so both members of the impacting pair arrive in contact and the
    // next step's narrowphase/solver resolves the response. Rotation is
    // integrated by the same fraction. Without an impact the fraction is 1.
    const Real ccdFraction = world.ComputeCcdFraction(fixedDt);
    for (Body& body : world.bodies) {
        if (!body.active || body.type == BodyType::Static) {
            continue;
        }
        if (IsDynamic(body) && !body.awake) {
            continue;
        }
        IntegrateTransform(body, body.linearVelocity, body.angularVelocity, fixedDt * ccdFraction);
    }

    if (solvedContactConstraints > 0U) {
        // Split impulse position correction: solve pseudo velocities, then
        // integrate them into transforms without altering real velocities.
        for (int iteration = 0; iteration < kPositionIterations; ++iteration) {
            for (ContactConstraint& constraint : world.constraints) {
                if (!contactActive(constraint)) {
                    continue;
                }
                for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                    PointConstraint& point = constraint.points[i];
                    if (point.normalMass <= 0.0F) {
                        continue;
                    }
                    const Real error = std::max(0.0F, point.penetration - kLinearSlop);
                    const Real correctionBias =
                        std::min(kBaumgarte * error / fixedDt, kMaxCorrectionVelocity);
                    const Vec2 pseudoVelocityA =
                        world.pseudoLinear[constraint.indexA] +
                        Cross(world.pseudoAngular[constraint.indexA], constraint.rA[i]);
                    const Vec2 pseudoVelocityB =
                        world.pseudoLinear[constraint.indexB] +
                        Cross(world.pseudoAngular[constraint.indexB], constraint.rB[i]);
                    const Real pseudoNormalVelocity =
                        Dot(pseudoVelocityB - pseudoVelocityA, constraint.normal);
                    const Real pseudoDelta =
                        (correctionBias - pseudoNormalVelocity) * point.normalMass;
                    const Real newPseudoImpulse = std::max(0.0F, point.pseudoImpulse + pseudoDelta);
                    const Real appliedPseudo = newPseudoImpulse - point.pseudoImpulse;
                    point.pseudoImpulse = newPseudoImpulse;
                    applyPseudoImpulse(constraint, i, constraint.normal * appliedPseudo);
                }
            }
        }

        for (Body& body : world.bodies) {
            if (!body.active || !IsDynamic(body) || !body.awake) {
                continue;
            }
            const std::size_t index = static_cast<std::size_t>(body.id.Index());
            IntegrateTransform(body, world.pseudoLinear[index], world.pseudoAngular[index],
                               fixedDt);
        }
    }

    // Save warm-start impulses for contacts solved this step.
    for (const ContactConstraint& constraint : world.constraints) {
        if (!contactActive(constraint)) {
            continue;
        }
        for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
            CacheEntry entry{};
            entry.idAValue = constraint.idAValue;
            entry.idBValue = constraint.idBValue;
            entry.pointIndex = i;
            entry.localPointA = constraint.points[i].localPointA;
            entry.localPointB = constraint.points[i].localPointB;
            entry.normalImpulse = constraint.points[i].normalImpulse;
            entry.tangentImpulse = constraint.points[i].tangentImpulse;
            world.currentCache.push_back(entry);
        }
    }
    std::sort(world.currentCache.begin(), world.currentCache.end(),
              [](const CacheEntry& a, const CacheEntry& b) noexcept {
                  if (a.idAValue != b.idAValue) {
                      return a.idAValue < b.idAValue;
                  }
                  if (a.idBValue != b.idBValue) {
                      return a.idBValue < b.idBValue;
                  }
                  return a.pointIndex < b.pointIndex;
              });
    world.previousCache.swap(world.currentCache);

    // Island sleep update. All dynamic members of an island share a common
    // timer; any non-slow member resets it for the whole island.
    std::fill(world.islandSlow.begin(), world.islandSlow.end(), 0U);
    std::fill(world.islandTimer.begin(), world.islandTimer.end(), 0.0F);
    const Real linearToleranceSquared = kLinearSleepTolerance * kLinearSleepTolerance;
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        world.islandSlow[root] = 1U;
        world.islandTimer[root] = std::numeric_limits<Real>::max();
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        const bool slow = body.linearVelocity.LengthSquared() <= linearToleranceSquared &&
                          std::fabs(body.angularVelocity) <= kAngularSleepTolerance;
        if (!slow) {
            world.islandSlow[root] = 0U;
        }
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        if (world.islandSlow[root] == 0U) {
            continue;
        }
        const Real candidate = world.sleepTimer[i] + fixedDt;
        if (candidate < world.islandTimer[root]) {
            world.islandTimer[root] = candidate;
        }
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        if (world.islandSlow[root] == 0U) {
            world.sleepTimer[i] = 0.0F;
            continue;
        }
        const Real timer = world.islandTimer[root];
        if (timer + kSleepTimerTolerance >= kTimeToSleep) {
            body.awake = false;
            body.linearVelocity = Vec2{};
            body.angularVelocity = 0.0F;
            body.force = Vec2{};
            body.torque = 0.0F;
            world.sleepTimer[i] = 0.0F;
        } else {
            world.sleepTimer[i] = timer;
        }
    }

    // Clear per-step forces and counters.
    for (Body& body : world.bodies) {
        if (!body.active) {
            continue;
        }
        body.force = Vec2{};
        body.torque = 0.0F;
    }
    world.stats.awakeBodies = 0U;
    world.stats.sleepingBodies = 0U;
    for (const Body& body : world.bodies) {
        if (!body.active) {
            continue;
        }
        if (IsDynamic(body)) {
            if (body.awake) {
                ++world.stats.awakeBodies;
            } else {
                ++world.stats.sleepingBodies;
            }
        } else if (body.type == BodyType::Kinematic) {
            ++world.stats.awakeBodies;
        }
    }
    world.stats.solvedContactConstraints = solvedContactConstraints;
    world.stats.solverIterations = solverIterations;
    world.RefreshJointViews();
    return true;
}

namespace {

[[nodiscard]] bool RayCircle(const Body& body, const Vec2& origin, const Vec2& direction,
                             Real maxDistance, RayCastHit& hit) noexcept {
    const Vec2 center = body.transform.Translation();
    const Real radius = body.shape.circle.radius;
    const Vec2 offset = origin - center;
    if (offset.LengthSquared() <= radius * radius) {
        hit.body = body.id;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }
    const Real b = Dot(offset, direction);
    const Real c = Dot(offset, offset) - radius * radius;
    const Real discriminant = b * b - c;
    if (discriminant < 0.0F) {
        return false;
    }
    const Real root = std::sqrt(discriminant);
    Real t = -b - root;
    if (t < 0.0F) {
        t = -b + root;
    }
    if (t < 0.0F || t > maxDistance) {
        return false;
    }
    const Vec2 point = origin + direction * t;
    hit.body = body.id;
    hit.point = point;
    hit.normal = (point - center).NormalizedOrZero();
    hit.distance = t;
    return true;
}

[[nodiscard]] bool RayConvexVertices(const std::array<Vec2, kMaxPolygonVertices>& localVertices,
                                     std::size_t vertexCount, const Transform2& transform,
                                     BodyId bodyId, const Vec2& origin, const Vec2& direction,
                                     Real maxDistance, RayCastHit& hit) noexcept {
    if (vertexCount < 3U || vertexCount > kMaxPolygonVertices) {
        return false;
    }
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    for (std::size_t i = 0U; i < vertexCount; ++i) {
        vertices[i] = transform.TransformPoint(localVertices[i]);
    }

    bool inside = true;
    for (std::size_t i = 0U; i < vertexCount; ++i) {
        const Vec2& a = vertices[i];
        const Vec2& b = vertices[(i + 1U) % vertexCount];
        const Vec2 edge = b - a;
        if (Cross(edge, origin - a) < -kShapeInsideTolerance) {
            inside = false;
            break;
        }
    }
    if (inside) {
        hit.body = bodyId;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }

    Real enter = 0.0F;
    Real exit = maxDistance;
    Vec2 enterNormal{};
    bool hasEnterNormal = false;
    for (std::size_t i = 0U; i < vertexCount; ++i) {
        const Vec2& a = vertices[i];
        const Vec2& b = vertices[(i + 1U) % vertexCount];
        const Vec2 edge = b - a;
        const Real numerator = Cross(edge, origin - a);
        const Real denominator = Cross(edge, direction);
        const Vec2 outward = Vec2{edge.y, -edge.x}.NormalizedOrZero();
        if (std::fabs(denominator) <= kDirectionTolerance) {
            if (numerator < 0.0F) {
                return false;
            }
            continue;
        }
        const Real t = -numerator / denominator;
        if (denominator > 0.0F) {
            if (t > enter) {
                enter = t;
                enterNormal = outward;
                hasEnterNormal = true;
            }
        } else if (t < exit) {
            exit = t;
        }
        if (enter > exit) {
            return false;
        }
    }
    if (!hasEnterNormal || enter < 0.0F || enter > maxDistance) {
        return false;
    }
    hit.body = bodyId;
    hit.point = origin + direction * enter;
    hit.normal = enterNormal;
    hit.distance = enter;
    return true;
}

[[nodiscard]] bool RayBody(const Body& body, const Vec2& origin, const Vec2& direction,
                           Real maxDistance, RayCastHit& hit) noexcept {
    if (body.shape.type == ShapeType::Circle) {
        return RayCircle(body, origin, direction, maxDistance, hit);
    }
    if (body.shape.type == ShapeType::Box) {
        std::array<Vec2, kMaxPolygonVertices> local{};
        const Real hw = body.shape.box.halfWidth;
        const Real hh = body.shape.box.halfHeight;
        local[0] = Vec2{-hw, -hh};
        local[1] = Vec2{hw, -hh};
        local[2] = Vec2{hw, hh};
        local[3] = Vec2{-hw, hh};
        return RayConvexVertices(local, 4U, body.transform, body.id, origin, direction, maxDistance,
                                 hit);
    }
    if (body.shape.type == ShapeType::ConvexPolygon) {
        return RayConvexVertices(body.shape.polygon.vertices, body.shape.polygon.vertexCount,
                                 body.transform, body.id, origin, direction, maxDistance, hit);
    }
    return false;
}

} // namespace

bool World::RayCast(const Vec2& origin, const Vec2& direction, Real maxDistance,
                    RayCastHit& outHit) const noexcept {
    if (!IsFiniteVec(origin) || !IsFiniteVec(direction) || !IsFiniteReal(maxDistance) ||
        maxDistance < 0.0F || direction.LengthSquared() <= 0.0F) {
        return false;
    }
    const Vec2 rayDirection = direction.NormalizedOrZero();
    bool found = false;
    RayCastHit best{};
    for (const Body& body : impl_->bodies) {
        if (!body.active) {
            continue;
        }
        RayCastHit candidate{};
        if (!RayBody(body, origin, rayDirection, maxDistance, candidate)) {
            continue;
        }
        if (!found || candidate.distance < best.distance) {
            found = true;
            best = candidate;
        }
    }
    if (!found) {
        return false;
    }
    outHit = best;
    return true;
}

std::vector<BodyId> World::QueryAabb(const AABB2& region) const {
    std::vector<BodyId> result;
    if (!IsFiniteVec(region.min) || !IsFiniteVec(region.max) || region.min.x > region.max.x ||
        region.min.y > region.max.y) {
        return result;
    }
    for (const Body& body : impl_->bodies) {
        if (!body.active) {
            continue;
        }
        const AABB2 bounds = detail::ComputeWorldAabbTrusted(body.shape, body.transform);
        if (bounds.Overlaps(region)) {
            result.push_back(body.id);
        }
    }
    return result;
}

WorldStats World::Stats() const noexcept {
    return impl_->stats;
}

std::vector<std::uint8_t> World::SaveSnapshot() const {
    const std::size_t bodySlots = impl_->bodies.size();
    const std::size_t jointSlots = impl_->joints.size();
    if (bodySlots > kSnapshotMaxSlots || jointSlots > kSnapshotMaxSlots ||
        impl_->handles.slots_.size() != bodySlots ||
        impl_->jointHandles.slots_.size() != jointSlots || impl_->sleepTimer.size() != bodySlots) {
        return {};
    }

    detail::SnapshotWriter writer;
    for (const std::uint8_t byte : kSnapshotMagic) {
        writer.WriteU8(byte);
    }
    writer.WriteU32(kSnapshotFormatVersion);
    writer.WriteU32(0U);
    writer.WriteVec2(impl_->gravity);

    writer.WriteU32(static_cast<std::uint32_t>(bodySlots));
    writer.WriteU32(impl_->handles.freeHead_);
    for (const auto& slot : impl_->handles.slots_) {
        writer.WriteU32(slot.generation);
        writer.WriteU32(slot.nextFree);
        writer.WriteBool(slot.alive);
    }
    // Sleep timers follow all body records in slot order.
    for (const Body& body : impl_->bodies) {
        WriteBodySnapshot(writer, body);
    }
    for (const Real timer : impl_->sleepTimer) {
        writer.WriteReal(timer);
    }

    writer.WriteU32(static_cast<std::uint32_t>(jointSlots));
    writer.WriteU32(impl_->jointHandles.freeHead_);
    for (const auto& slot : impl_->jointHandles.slots_) {
        writer.WriteU32(slot.generation);
        writer.WriteU32(slot.nextFree);
        writer.WriteBool(slot.alive);
    }
    for (const JointRecord& joint : impl_->joints) {
        WriteJointSnapshot(writer, joint);
    }

    writer.WriteU32(static_cast<std::uint32_t>(impl_->previousTouching.size()));
    for (const TouchingPair& touching : impl_->previousTouching) {
        writer.WriteU32(touching.indexA);
        writer.WriteU32(touching.indexB);
        writer.WriteBool(touching.isSensor);
    }
    writer.WriteU32(static_cast<std::uint32_t>(impl_->previousCache.size()));
    for (const CacheEntry& entry : impl_->previousCache) {
        writer.WriteU64(entry.idAValue);
        writer.WriteU64(entry.idBValue);
        writer.WriteU8(entry.pointIndex);
        writer.WriteVec2(entry.localPointA);
        writer.WriteVec2(entry.localPointB);
        writer.WriteReal(entry.normalImpulse);
        writer.WriteReal(entry.tangentImpulse);
    }

    const std::uint64_t checksum = detail::SnapshotChecksum(writer.Bytes());
    writer.WriteU64(checksum);
    return writer.Take();
}

SnapshotLoadResult World::LoadSnapshot(std::span<const std::uint8_t> data) {
    if (data.size() < sizeof(kSnapshotMagic)) {
        return SnapshotLoadResult{SnapshotError::TruncatedData};
    }
    for (std::size_t i = 0U; i < sizeof(kSnapshotMagic); ++i) {
        if (data[i] != kSnapshotMagic[i]) {
            return SnapshotLoadResult{SnapshotError::InvalidFormat};
        }
    }
    if (data.size() < kSnapshotHeaderSize) {
        return SnapshotLoadResult{SnapshotError::TruncatedData};
    }
    const auto readU32At = [&data](std::size_t offset) noexcept {
        return static_cast<std::uint32_t>(data[offset]) |
               (static_cast<std::uint32_t>(data[offset + 1U]) << 8U) |
               (static_cast<std::uint32_t>(data[offset + 2U]) << 16U) |
               (static_cast<std::uint32_t>(data[offset + 3U]) << 24U);
    };
    const std::uint32_t version = readU32At(8U);
    if (version != kSnapshotFormatVersion) {
        return SnapshotLoadResult{SnapshotError::UnsupportedVersion};
    }
    const std::uint32_t flags = readU32At(12U);
    if (flags != 0U) {
        return SnapshotLoadResult{SnapshotError::InvalidFormat};
    }
    constexpr std::size_t kChecksumSize = 8U;
    if (data.size() < kSnapshotHeaderSize + kChecksumSize) {
        return SnapshotLoadResult{SnapshotError::TruncatedData};
    }
    const std::span<const std::uint8_t> payload = data.first(data.size() - kChecksumSize);
    std::uint64_t storedChecksum = 0ULL;
    for (std::size_t i = 0U; i < kChecksumSize; ++i) {
        storedChecksum |= static_cast<std::uint64_t>(data[payload.size() + i]) << (8U * i);
    }

    detail::SnapshotReader reader(payload.subspan(kSnapshotHeaderSize));
    const auto failure = [&reader]() noexcept {
        return SnapshotLoadResult{reader.Truncated() ? SnapshotError::TruncatedData
                                                     : SnapshotError::InvalidData};
    };

    Impl restored{};
    if (!reader.ReadVec2(restored.gravity) || !IsFiniteVec(restored.gravity)) {
        if (reader.Ok()) {
            reader.Fail();
        }
        return failure();
    }

    const auto readSlotTable = [&reader](std::uint32_t slotCount, std::uint32_t freeHead,
                                         auto& slots) noexcept -> bool {
        if (slotCount > kSnapshotMaxSlots) {
            reader.Fail();
            return false;
        }
        if (static_cast<std::uint64_t>(slotCount) * 9ULL > reader.Remaining()) {
            reader.Fail();
            return false;
        }
        if (freeHead != kInvalidSlot && freeHead >= slotCount) {
            reader.Fail();
            return false;
        }
        slots.resize(static_cast<std::size_t>(slotCount));
        for (std::uint32_t i = 0U; i < slotCount; ++i) {
            auto& slot = slots[i];
            if (!reader.ReadU32(slot.generation) || !reader.ReadU32(slot.nextFree) ||
                !reader.ReadBool(slot.alive)) {
                return false;
            }
            if (slot.generation == 0U) {
                reader.Fail();
                return false;
            }
            if (slot.alive && slot.nextFree != kInvalidSlot) {
                reader.Fail();
                return false;
            }
            if (!slot.alive && slot.nextFree != kInvalidSlot && slot.nextFree >= slotCount) {
                reader.Fail();
                return false;
            }
        }
        std::vector<std::uint8_t> visited(slotCount, 0U);
        std::uint32_t deadSlots = 0U;
        for (std::uint32_t i = 0U; i < slotCount; ++i) {
            if (!slots[i].alive) {
                ++deadSlots;
            }
        }
        if (freeHead == kInvalidSlot) {
            if (deadSlots != 0U) {
                reader.Fail();
                return false;
            }
            return true;
        }
        std::uint32_t index = freeHead;
        std::uint32_t visitedCount = 0U;
        while (index != kInvalidSlot) {
            if (index >= slotCount || visited[index] != 0U || slots[index].alive) {
                reader.Fail();
                return false;
            }
            visited[index] = 1U;
            ++visitedCount;
            index = slots[index].nextFree;
        }
        if (visitedCount != deadSlots) {
            reader.Fail();
            return false;
        }
        return true;
    };

    std::uint32_t bodySlotCount = 0U;
    std::uint32_t bodyFreeHead = kInvalidSlot;
    if (!reader.ReadU32(bodySlotCount) || !reader.ReadU32(bodyFreeHead) ||
        !readSlotTable(bodySlotCount, bodyFreeHead, restored.handles.slots_)) {
        return failure();
    }
    restored.handles.freeHead_ = bodyFreeHead;
    restored.ResizeBodySlots(static_cast<std::size_t>(bodySlotCount));
    for (std::uint32_t i = 0U; i < bodySlotCount; ++i) {
        Body body{};
        if (!ReadBodySnapshot(reader, body, i)) {
            return failure();
        }
        restored.bodies[i] = body;
    }
    for (std::uint32_t i = 0U; i < bodySlotCount; ++i) {
        if (!reader.ReadReal(restored.sleepTimer[i]) || !IsFiniteReal(restored.sleepTimer[i]) ||
            restored.sleepTimer[i] < 0.0F) {
            if (reader.Ok()) {
                reader.Fail();
            }
            return failure();
        }
    }
    std::uint32_t activeBodyCount = 0U;
    for (std::uint32_t i = 0U; i < bodySlotCount; ++i) {
        const Body& body = restored.bodies[i];
        const auto& slot = restored.handles.slots_[i];
        if (body.active) {
            ++activeBodyCount;
            if (!slot.alive || body.id != BodyId::FromParts(i, slot.generation)) {
                reader.Fail();
                return failure();
            }
        } else if (slot.alive) {
            reader.Fail();
            return failure();
        }
    }

    std::uint32_t jointSlotCount = 0U;
    std::uint32_t jointFreeHead = kInvalidSlot;
    if (!reader.ReadU32(jointSlotCount) || !reader.ReadU32(jointFreeHead) ||
        !readSlotTable(jointSlotCount, jointFreeHead, restored.jointHandles.slots_)) {
        return failure();
    }
    restored.jointHandles.freeHead_ = jointFreeHead;
    restored.joints.resize(static_cast<std::size_t>(jointSlotCount));
    for (std::uint32_t i = 0U; i < jointSlotCount; ++i) {
        JointRecord joint{};
        if (!ReadJointSnapshot(reader, joint)) {
            return failure();
        }
        restored.joints[i] = joint;
    }
    std::uint32_t activeJointCount = 0U;
    for (std::uint32_t i = 0U; i < jointSlotCount; ++i) {
        const JointRecord& joint = restored.joints[i];
        const auto& slot = restored.jointHandles.slots_[i];
        if (joint.active) {
            ++activeJointCount;
            if (!slot.alive || joint.id != JointId::FromParts(i, slot.generation) ||
                !restored.handles.IsAlive(joint.bodyA) || !restored.handles.IsAlive(joint.bodyB) ||
                joint.bodyA == joint.bodyB) {
                reader.Fail();
                return failure();
            }
        } else if (slot.alive) {
            reader.Fail();
            return failure();
        }
    }

    std::uint32_t touchingCount = 0U;
    if (!reader.ReadU32(touchingCount)) {
        return failure();
    }
    if (static_cast<std::uint64_t>(touchingCount) * 9ULL > reader.Remaining()) {
        reader.Fail();
        return failure();
    }
    restored.previousTouching.resize(touchingCount);
    for (std::uint32_t i = 0U; i < touchingCount; ++i) {
        TouchingPair& touching = restored.previousTouching[i];
        bool isSensor = false;
        if (!reader.ReadU32(touching.indexA) || !reader.ReadU32(touching.indexB) ||
            !reader.ReadBool(isSensor)) {
            return failure();
        }
        touching.isSensor = isSensor;
        if (touching.indexA >= bodySlotCount || touching.indexB >= bodySlotCount ||
            touching.indexA >= touching.indexB || !restored.bodies[touching.indexA].active ||
            !restored.bodies[touching.indexB].active) {
            reader.Fail();
            return failure();
        }
    }

    std::uint32_t cacheCount = 0U;
    if (!reader.ReadU32(cacheCount)) {
        return failure();
    }
    if (static_cast<std::uint64_t>(cacheCount) * 41ULL > reader.Remaining()) {
        reader.Fail();
        return failure();
    }
    restored.previousCache.resize(cacheCount);
    for (std::uint32_t i = 0U; i < cacheCount; ++i) {
        CacheEntry& entry = restored.previousCache[i];
        if (!reader.ReadU64(entry.idAValue) || !reader.ReadU64(entry.idBValue) ||
            !reader.ReadU8(entry.pointIndex) || !reader.ReadVec2(entry.localPointA) ||
            !reader.ReadVec2(entry.localPointB) || !reader.ReadReal(entry.normalImpulse) ||
            !reader.ReadReal(entry.tangentImpulse)) {
            return failure();
        }
        const BodyId idA =
            BodyId::FromParts(static_cast<std::uint32_t>(entry.idAValue & 0xFFFFFFFFULL),
                              static_cast<std::uint32_t>(entry.idAValue >> 32U));
        const BodyId idB =
            BodyId::FromParts(static_cast<std::uint32_t>(entry.idBValue & 0xFFFFFFFFULL),
                              static_cast<std::uint32_t>(entry.idBValue >> 32U));
        if (entry.pointIndex > 1U || !IsFiniteVec(entry.localPointA) ||
            !IsFiniteVec(entry.localPointB) || !IsFiniteReal(entry.normalImpulse) ||
            !IsFiniteReal(entry.tangentImpulse) || !restored.handles.IsAlive(idA) ||
            !restored.handles.IsAlive(idB)) {
            reader.Fail();
            return failure();
        }
    }

    if (!reader.AtEnd()) {
        return SnapshotLoadResult{SnapshotError::InvalidData};
    }
    // Parse first so truncated files report TruncatedData instead of a checksum
    // mismatch; only a complete payload can be authenticated.
    if (detail::SnapshotChecksum(payload) != storedChecksum) {
        return SnapshotLoadResult{SnapshotError::InvalidData};
    }

    restored.bodyCount = activeBodyCount;
    restored.jointCount = activeJointCount;
    restored.ReserveForCount(static_cast<std::size_t>(activeBodyCount));
    restored.ReserveForJoints(static_cast<std::size_t>(jointSlotCount));
    restored.RefreshJointViews();
    restored.stats = WorldStats{};
    restored.stats.bodyCount = restored.bodyCount;
    for (const Body& body : restored.bodies) {
        if (!body.active) {
            continue;
        }
        if (IsDynamic(body)) {
            if (body.awake) {
                ++restored.stats.awakeBodies;
            } else {
                ++restored.stats.sleepingBodies;
            }
        } else if (body.type == BodyType::Kinematic) {
            ++restored.stats.awakeBodies;
        }
    }
    *impl_ = std::move(restored);
    return SnapshotLoadResult{SnapshotError::None};
}

void World::DrawDebug(const DebugDraw& draw, const DebugDrawOptions& options) const noexcept {
    const auto line = [&draw](const Vec2& from, const Vec2& to, DebugColor color) noexcept {
        if (draw.line != nullptr) {
            draw.line(draw.userData, from, to, color);
        }
    };
    const auto point = [&draw](const Vec2& position, Real size, DebugColor color) noexcept {
        if (draw.point != nullptr) {
            draw.point(draw.userData, position, size, color);
        }
    };
    const Real markerSize = options.markerSize > 0.0F ? options.markerSize : 0.0F;
    const std::uint32_t circleSegments =
        options.circleSegments < 3U
            ? 3U
            : (options.circleSegments > 256U ? 256U : options.circleSegments);

    if (options.shapes) {
        for (const Body& body : impl_->bodies) {
            if (!body.active) {
                continue;
            }
            DebugColor color = kDebugColorShapeDynamic;
            if (body.type == BodyType::Static) {
                color = kDebugColorShapeStatic;
            } else if (body.type == BodyType::Kinematic) {
                color = kDebugColorShapeKinematic;
            } else if (options.sleepState && !body.awake) {
                color = kDebugColorShapeSleeping;
            }
            const Transform2& transform = body.transform;
            switch (body.shape.type) {
            case ShapeType::Circle: {
                const Real radius = body.shape.circle.radius;
                Vec2 previous{transform.TransformPoint(Vec2{radius, 0.0F})};
                for (std::uint32_t i = 1U; i <= circleSegments; ++i) {
                    const Real angle = kTwoPi * static_cast<Real>(i == circleSegments ? 0U : i) /
                                       static_cast<Real>(circleSegments);
                    const Vec2 current = transform.TransformPoint(
                        Vec2{std::cos(angle) * radius, std::sin(angle) * radius});
                    line(previous, current, color);
                    previous = current;
                }
                break;
            }
            case ShapeType::Box: {
                const Real hw = body.shape.box.halfWidth;
                const Real hh = body.shape.box.halfHeight;
                const Vec2 corners[4] = {
                    transform.TransformPoint(Vec2{-hw, -hh}),
                    transform.TransformPoint(Vec2{hw, -hh}),
                    transform.TransformPoint(Vec2{hw, hh}),
                    transform.TransformPoint(Vec2{-hw, hh}),
                };
                for (int i = 0; i < 4; ++i) {
                    line(corners[i], corners[(i + 1) % 4], color);
                }
                break;
            }
            case ShapeType::ConvexPolygon: {
                const std::size_t count = body.shape.polygon.vertexCount;
                if (count >= 2U) {
                    Vec2 previous = transform.TransformPoint(body.shape.polygon.vertices[0]);
                    const Vec2 first = previous;
                    for (std::size_t i = 1U; i < count; ++i) {
                        const Vec2 current =
                            transform.TransformPoint(body.shape.polygon.vertices[i]);
                        line(previous, current, color);
                        previous = current;
                    }
                    line(previous, first, color);
                }
                break;
            }
            }
        }
    }

    if (options.aabbs) {
        for (const Body& body : impl_->bodies) {
            if (!body.active) {
                continue;
            }
            const AABB2 aabb = ComputeWorldAabb(body.shape, body.transform);
            const Vec2 corners[4] = {
                Vec2{aabb.min.x, aabb.min.y},
                Vec2{aabb.max.x, aabb.min.y},
                Vec2{aabb.max.x, aabb.max.y},
                Vec2{aabb.min.x, aabb.max.y},
            };
            for (int i = 0; i < 4; ++i) {
                line(corners[i], corners[(i + 1) % 4], kDebugColorAabb);
            }
        }
    }

    if (options.velocities || options.centerOfMass) {
        for (const Body& body : impl_->bodies) {
            if (!body.active) {
                continue;
            }
            const Vec2 center = WorldCenterOfMass(body);
            if (options.centerOfMass) {
                point(center, markerSize, kDebugColorCenterOfMass);
            }
            if (options.velocities && body.type == BodyType::Dynamic) {
                line(center, center + body.linearVelocity * options.velocityScale,
                     kDebugColorVelocity);
            }
        }
    }

    if (options.joints) {
        for (const JointView& joint : impl_->jointViews) {
            line(joint.worldAnchorA, joint.worldAnchorB, kDebugColorJoint);
            point(joint.worldAnchorA, markerSize, kDebugColorJointAnchor);
            point(joint.worldAnchorB, markerSize, kDebugColorJointAnchor);
        }
    }

    if (options.contacts) {
        for (const ContactView& contact : impl_->contacts) {
            const ContactManifold& manifold = contact.manifold;
            for (std::uint8_t i = 0U; i < manifold.pointCount && i < 2U; ++i) {
                const ContactPoint& contactPoint = manifold.points[i];
                point(contactPoint.position, markerSize, kDebugColorContactPoint);
                if (options.contactNormals) {
                    const Vec2 end =
                        contactPoint.position + manifold.normal * options.contactNormalLength;
                    line(contactPoint.position, end, kDebugColorContactNormal);
                }
            }
        }
    }
}

const char* SnapshotErrorName(SnapshotError error) noexcept {
    switch (error) {
    case SnapshotError::None:
        return "none";
    case SnapshotError::InvalidFormat:
        return "invalid snapshot format";
    case SnapshotError::UnsupportedVersion:
        return "unsupported snapshot version";
    case SnapshotError::TruncatedData:
        return "truncated snapshot data";
    case SnapshotError::InvalidData:
        return "invalid snapshot data";
    }
    return "unknown snapshot error";
}

std::span<const Body> World::Bodies() const noexcept {
    return std::span<const Body>(impl_->bodies.data(), impl_->bodies.size());
}

std::span<const ContactView> World::Contacts() const noexcept {
    return std::span<const ContactView>(impl_->contacts.data(), impl_->contacts.size());
}

std::span<const ContactEvent> World::ContactEvents() const noexcept {
    return std::span<const ContactEvent>(impl_->events.data(), impl_->events.size());
}

// __APPEND__
} // namespace vectors
