#include "vectors/world/world3.hpp"

#include "collision/ccd3d.hpp"
#include "vectors/collision/broadphase3.hpp"
#include "vectors/collision/mass_properties3d.hpp"
#include "vectors/collision/narrowphase3d.hpp"
#include "vectors/core/handle.hpp"
#include "vectors/math/basis3.hpp"
#include "vectors/math/mat3.hpp"
#include "vectors/math/quat.hpp"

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

[[nodiscard]] bool IsFiniteVec3(const Vec3& value) noexcept {
    return IsFiniteReal(value.x) && IsFiniteReal(value.y) && IsFiniteReal(value.z);
}

[[nodiscard]] bool IsFiniteQuat(const Quat& value) noexcept {
    return IsFiniteReal(value.w) && IsFiniteReal(value.x) && IsFiniteReal(value.y) &&
           IsFiniteReal(value.z);
}

[[nodiscard]] bool IsFiniteTransform3(const Transform3& transform) noexcept {
    const Quat& rotation = transform.Rotation();
    if (!IsFiniteVec3(transform.Translation()) || !IsFiniteQuat(rotation)) {
        return false;
    }
    const Real normSquared = rotation.LengthSquared();
    return normSquared > 0.0F && IsFiniteReal(normSquared) &&
           std::fabs(normSquared - 1.0F) <= 1.0e-2F;
}

[[nodiscard]] bool IsDynamic(const Body3& body) noexcept {
    return body.type == BodyType::Dynamic;
}

// Below this magnitude a kinematic body is treated as stationary so sleeping
// islands attached to it are not woken by numerical noise.
constexpr Real kKinematicMotionTolerance = 1.0e-6F;

[[nodiscard]] bool IsMovingKinematic(const Body3& body) noexcept {
    if (body.type != BodyType::Kinematic) {
        return false;
    }
    const Real linearSquared = body.linearVelocity.LengthSquared();
    const Real angularSquared = body.angularVelocity.LengthSquared();
    return linearSquared > kKinematicMotionTolerance * kKinematicMotionTolerance ||
           angularSquared > kKinematicMotionTolerance * kKinematicMotionTolerance;
}

[[nodiscard]] Vec3 WorldCenterOfMass(const Body3& body) noexcept {
    return body.transform.Translation() + body.transform.Rotation().Rotate(body.centerOfMass);
}

[[nodiscard]] Vec3 PointVelocity(const Body3& body, const Vec3& leverArm) noexcept {
    return body.linearVelocity + Cross(body.angularVelocity, leverArm);
}

void UpdateInverseInertiaWorld(Body3& body) noexcept {
    if (!IsDynamic(body)) {
        body.inverseInertiaWorld = Mat3::Zero();
        return;
    }
    const Mat3 rotation = body.transform.Rotation().ToMat3();
    body.inverseInertiaWorld = rotation * body.inverseInertia * rotation.Transposed();
}

void ApplyImpulseToBody(Body3& body, const Vec3& leverArm, const Vec3& impulse) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    body.linearVelocity += impulse * body.inverseMass;
    body.angularVelocity += body.inverseInertiaWorld * Cross(leverArm, impulse);
}

void ApplyAngularImpulseToBody(Body3& body, const Vec3& impulse) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    body.angularVelocity += body.inverseInertiaWorld * impulse;
}

void ApplyPseudoImpulseToVelocity(const Body3& body, const Vec3& leverArm, const Vec3& impulse,
                                  Vec3& pseudoLinear, Vec3& pseudoAngular) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    pseudoLinear += impulse * body.inverseMass;
    pseudoAngular += body.inverseInertiaWorld * Cross(leverArm, impulse);
}

[[nodiscard]] Vec3 ApplyPointMassMatrix(const Body3& bodyA, const Body3& bodyB, const Vec3& rA,
                                        const Vec3& rB, const Vec3& direction) noexcept {
    const Real inverseMassSum = bodyA.inverseMass + bodyB.inverseMass;
    const Vec3 termA = Cross(rA, bodyA.inverseInertiaWorld * Cross(rA, direction));
    const Vec3 termB = Cross(rB, bodyB.inverseInertiaWorld * Cross(rB, direction));
    return direction * inverseMassSum - termA - termB;
}

[[nodiscard]] bool InvertPointMassBlock(const Body3& bodyA, const Body3& bodyB, const Vec3& rA,
                                        const Vec3& rB, Mat3& outInverse) noexcept {
    const Vec3 column0 = ApplyPointMassMatrix(bodyA, bodyB, rA, rB, Vec3{1.0F, 0.0F, 0.0F});
    const Vec3 column1 = ApplyPointMassMatrix(bodyA, bodyB, rA, rB, Vec3{0.0F, 1.0F, 0.0F});
    const Vec3 column2 = ApplyPointMassMatrix(bodyA, bodyB, rA, rB, Vec3{0.0F, 0.0F, 1.0F});
    const Mat3 block{column0, column1, column2};
    if (!block.TryInverse(outInverse)) {
        outInverse = Mat3::Zero();
        return false;
    }
    return true;
}

[[nodiscard]] bool InvertAngularBlock(const Body3& bodyA, const Body3& bodyB,
                                      Mat3& outInverse) noexcept {
    const Mat3 block = bodyA.inverseInertiaWorld + bodyB.inverseInertiaWorld;
    if (!block.TryInverse(outInverse)) {
        outInverse = Mat3::Zero();
        return false;
    }
    return true;
}

[[nodiscard]] bool InvertSymmetric2x2(Real k11, Real k12, Real k22, Real& invK11, Real& invK12,
                                      Real& invK22) noexcept {
    const Real determinant = k11 * k22 - k12 * k12;
    if (!IsFiniteReal(determinant) || determinant <= 1.0e-20F) {
        invK11 = 0.0F;
        invK12 = 0.0F;
        invK22 = 0.0F;
        return false;
    }
    const Real invDeterminant = 1.0F / determinant;
    invK11 = k22 * invDeterminant;
    invK12 = -k12 * invDeterminant;
    invK22 = k11 * invDeterminant;
    return true;
}

[[nodiscard]] Real EffectiveMass(const Vec3& leverArm, const Vec3& axis,
                                 const Body3& body) noexcept {
    const Vec3 angularLever = Cross(leverArm, axis);
    return body.inverseMass + Dot(angularLever, body.inverseInertiaWorld * angularLever);
}

[[nodiscard]] Real ClampSymmetric(Real value, Real limit) noexcept {
    return std::clamp(value, -limit, limit);
}

[[nodiscard]] Vec3 ClampMagnitude(const Vec3& value, Real limit) noexcept {
    const Real length = value.Length();
    if (length <= limit || length <= 0.0F) {
        return value;
    }
    return value * (limit / length);
}

[[nodiscard]] Quat RelativeOrientation(const Body3& bodyA, const Body3& bodyB) noexcept {
    return bodyA.transform.Rotation().Conjugate() * bodyB.transform.Rotation();
}

// Returns the orientation error of B relative to its reference orientation in
// A's local frame: qRel * qRef^-1 where qRel = qA^-1 * qB.
[[nodiscard]] Quat RelativeOrientationError(const Body3& bodyA, const Body3& bodyB,
                                            const Quat& referenceOrientation) noexcept {
    return (RelativeOrientation(bodyA, bodyB) * referenceOrientation.Conjugate()).Normalized();
}

[[nodiscard]] Vec3 RotationVectorFromQuat(const Quat& value) noexcept {
    Quat normalized = value.Normalized();
    if (normalized.w < 0.0F) {
        normalized = Quat{-normalized.w, -normalized.x, -normalized.y, -normalized.z};
    }
    const Vec3 imaginary{normalized.x, normalized.y, normalized.z};
    const Real length = imaginary.Length();
    if (length <= 1.0e-7F) {
        return imaginary * 2.0F;
    }
    const Real angle = 2.0F * std::atan2(length, normalized.w);
    return imaginary * (angle / length);
}

[[nodiscard]] Vec3 RelativeRotationErrorWorld(const Body3& bodyA, const Body3& bodyB,
                                              const Quat& referenceOrientation) noexcept {
    const Vec3 localError =
        RotationVectorFromQuat(RelativeOrientationError(bodyA, bodyB, referenceOrientation));
    return bodyA.transform.Rotation().Rotate(localError);
}

[[nodiscard]] Real HingeAngle(const Body3& bodyA, const Body3& bodyB, const Quat& reference,
                              const Vec3& localAxisA) noexcept {
    const Quat error = RelativeOrientationError(bodyA, bodyB, reference);
    const Real sineHalf = Dot(Vec3{error.x, error.y, error.z}, localAxisA);
    return WrapAngle(2.0F * std::atan2(sineHalf, error.w));
}

struct PointConstraint3 {
    Vec3 position{};
    Vec3 localPointA{};
    Vec3 localPointB{};
    Real penetration = 0.0F;
    Real normalImpulse = 0.0F;
    Real tangentImpulse1 = 0.0F;
    Real tangentImpulse2 = 0.0F;
    Real pseudoImpulse = 0.0F;
    Real normalMass = 0.0F;
    Real tangentMass1 = 0.0F;
    Real tangentMass2 = 0.0F;
    Real restitutionBias = 0.0F;
};

struct ContactConstraint3 {
    std::uint32_t indexA = 0U;
    std::uint32_t indexB = 0U;
    std::uint64_t idAValue = 0U;
    std::uint64_t idBValue = 0U;
    Vec3 normal{};
    Vec3 tangent1{};
    Vec3 tangent2{};
    Vec3 rA[kMaxManifoldPoints3]{};
    Vec3 rB[kMaxManifoldPoints3]{};
    PointConstraint3 points[kMaxManifoldPoints3]{};
    Real friction = 0.0F;
    Real restitution = 0.0F;
    std::uint8_t pointCount = 0U;
};

struct CacheEntry3 {
    std::uint64_t idAValue = 0U;
    std::uint64_t idBValue = 0U;
    std::uint8_t pointIndex = 0U;
    Vec3 localPointA{};
    Vec3 localPointB{};
    Real normalImpulse = 0.0F;
    Real tangentImpulse1 = 0.0F;
    Real tangentImpulse2 = 0.0F;
};

struct TouchingPair3 {
    std::uint32_t indexA = 0U;
    std::uint32_t indexB = 0U;
    bool isSensor = false;
};

[[nodiscard]] constexpr bool PairLess(TouchingPair3 a, TouchingPair3 b) noexcept {
    if (a.indexA != b.indexA) {
        return a.indexA < b.indexA;
    }
    return a.indexB < b.indexB;
}

struct JointRecord3 {
    JointId id{};
    BodyId bodyA{};
    BodyId bodyB{};
    Joint3Type type = Joint3Type::BallSocket;
    bool active = false;
    bool collideConnected = false;
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    Vec3 localAxisA{1.0F, 0.0F, 0.0F};
    Real length = 0.0F;
    Quat referenceOrientation{};
    bool enableLimit = false;
    Real lower = 0.0F;
    Real upper = 0.0F;
    bool enableMotor = false;
    Real motorSpeed = 0.0F;
    Real maxMotorForceOrTorque = 0.0F;

    // Per-step solver cache.
    Vec3 rA{};
    Vec3 rB{};
    Vec3 worldAnchorA{};
    Vec3 worldAnchorB{};
    Vec3 axis{1.0F, 0.0F, 0.0F};
    Vec3 basis1{0.0F, 1.0F, 0.0F};
    Vec3 basis2{0.0F, 0.0F, 1.0F};
    Real jointAngle = 0.0F;
    Real translation = 0.0F;
    Mat3 pointInverseMass{};
    Mat3 angularInverseMass{};
    Real massAxis = 0.0F;
    Real invK11 = 0.0F;
    Real invK12 = 0.0F;
    Real invK22 = 0.0F;
    int limitState = 0;

    // Accumulated impulses for warm starting.
    Real distanceImpulse = 0.0F;
    Vec3 pointImpulse{};
    Real perpImpulse1 = 0.0F;
    Real perpImpulse2 = 0.0F;
    Vec3 angularImpulse{};
    Real motorImpulse = 0.0F;
    Real lowerImpulse = 0.0F;
    Real upperImpulse = 0.0F;
};

/// Maximum local-space anchor movement for reusing a warm-start impulse.
constexpr Real kContactMatchDistance3 = 0.1F;

constexpr Real kShapeInsideTolerance = 1.0e-6F;
constexpr Real kDirectionTolerance = 1.0e-8F;
constexpr Real kSleepTimerTolerance = 1.0e-4F;
constexpr std::uint32_t kInvalidIndex = std::numeric_limits<std::uint32_t>::max();

const CacheEntry3* FindCacheEntry(const std::vector<CacheEntry3>& cache, std::uint64_t idAValue,
                                  std::uint64_t idBValue, const Vec3& localPointA,
                                  const Vec3& localPointB) noexcept {
    if (cache.empty()) {
        return nullptr;
    }
    const auto lower = std::lower_bound(
        cache.begin(), cache.end(), std::pair<std::uint64_t, std::uint64_t>{idAValue, idBValue},
        [](const CacheEntry3& entry, const std::pair<std::uint64_t, std::uint64_t>& key) noexcept {
            if (entry.idAValue != key.first) {
                return entry.idAValue < key.first;
            }
            return entry.idBValue < key.second;
        });

    const Real maxDistanceSquared = kContactMatchDistance3 * kContactMatchDistance3;
    const CacheEntry3* best = nullptr;
    Real bestDistanceSquared = maxDistanceSquared * 2.0F;
    for (auto it = lower; it != cache.end() && it->idAValue == idAValue && it->idBValue == idBValue;
         ++it) {
        const Vec3 deltaA = it->localPointA - localPointA;
        const Vec3 deltaB = it->localPointB - localPointB;
        const Real distanceASquared = deltaA.LengthSquared();
        const Real distanceBSquared = deltaB.LengthSquared();
        if (distanceASquared > maxDistanceSquared || distanceBSquared > maxDistanceSquared) {
            continue;
        }
        const Real distanceSquared = distanceASquared + distanceBSquared;
        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            best = &(*it);
        }
    }
    return best;
}

void IntegrateTransform(Body3& body, const Vec3& linearVelocity, const Vec3& angularVelocity,
                        Real dt) noexcept {
    if (body.type == BodyType::Static) {
        return;
    }
    const Vec3 centerOfMass = WorldCenterOfMass(body);
    const Vec3 newCenterOfMass = centerOfMass + linearVelocity * dt;
    const Vec3 angularStep = angularVelocity * dt;
    const Quat deltaRotation =
        Quat{1.0F, 0.5F * angularStep.x, 0.5F * angularStep.y, 0.5F * angularStep.z}.Normalized();
    const Quat newRotation = (deltaRotation * body.transform.Rotation()).Normalized();
    const Vec3 newOrigin = newCenterOfMass - newRotation.Rotate(body.centerOfMass);
    body.transform = Transform3{newRotation, newOrigin};
    UpdateInverseInertiaWorld(body);
}

void WakeDynamicBody(Body3& body, Real& sleepTimer) noexcept {
    if (!IsDynamic(body)) {
        return;
    }
    if (!body.awake) {
        body.awake = true;
    }
    sleepTimer = 0.0F;
}

} // namespace

struct World3::Impl {
    HandlePool<BodyTag> handles;
    HandlePool<JointTag> jointHandles;
    std::vector<Body3> bodies;
    std::vector<JointRecord3> joints;
    std::vector<Joint3View> jointViews;

    // Per-body-slot solver scratch. Sized when body slots are created so Step
    // never allocates.
    std::vector<Vec3> pseudoLinear;
    std::vector<Vec3> pseudoAngular;
    std::vector<Real> sleepTimer;
    std::vector<std::uint32_t> parent;
    std::vector<std::uint8_t> wasAwake;
    std::vector<std::uint8_t> islandAwake;
    std::vector<std::uint8_t> islandSlow;
    std::vector<Real> islandTimer;

    Broadphase3 broadphase;
    std::vector<PairKey> pairs;
    std::vector<PairKey> blockedPairs;
    std::vector<ContactConstraint3> constraints;
    std::vector<ContactView3> contacts;
    std::vector<TouchingPair3> previousTouching;
    std::vector<TouchingPair3> currentTouching;
    std::vector<ContactEvent3> events;
    std::vector<CacheEntry3> previousCache;
    std::vector<CacheEntry3> currentCache;

    WorldStats stats;
    Vec3 gravity = kDefaultGravity3;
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
        previousCache.reserve(pairSlots * 4U);
        currentCache.reserve(pairSlots * 4U);
    }

    void ReserveForJoints(std::size_t count) {
        jointHandles.Reserve(count);
        joints.reserve(count);
        jointViews.reserve(count);
        blockedPairs.reserve(count);
    }

    [[nodiscard]] Real ComputeCcdFraction(Real fixedDt) noexcept;
    void RefreshJointViews() noexcept;
    void RemoveJointsForBody(BodyId removedId) noexcept;
    void PurgeBodyFromCaches(BodyId removedId, std::uint32_t removedIndex) noexcept;
    [[nodiscard]] bool ValidateJointBodies(BodyId a, BodyId b, Joint3Error& error) const noexcept;
};

Real World3::Impl::ComputeCcdFraction(Real fixedDt) noexcept {
    const auto moving = [](const Body3& body) noexcept {
        return (IsDynamic(body) && body.awake) || body.type == BodyType::Kinematic;
    };

    bool hasContinuous = false;
    for (const Body3& body : bodies) {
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
        const Body3& bodyA = bodies[i];
        if (!bodyA.active || !moving(bodyA) || bodyA.motionQuality != MotionQuality::Continuous) {
            continue;
        }
        const Vec3 displacementA = bodyA.linearVelocity * fixedDt;
        for (std::size_t j = 0U; j < count; ++j) {
            if (j == i) {
                continue;
            }
            const Body3& bodyB = bodies[j];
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
            const Vec3 displacementB = bodyBMoving ? bodyB.linearVelocity * fixedDt : Vec3{};
            const detail::SweepResult3 sweep =
                detail::SweepShapes3D(bodyA.shape, bodyA.transform, displacementA, bodyB.shape,
                                      bodyB.transform, displacementB);
            if (sweep.hit && sweep.fraction < minFraction) {
                minFraction = sweep.fraction;
            }
        }
    }
    return minFraction;
}

void World3::Impl::RefreshJointViews() noexcept {
    Impl& world = *this;
    world.jointViews.clear();
    for (const JointRecord3& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        const Body3* bodyA = world.handles.IsAlive(joint.bodyA)
                                 ? &world.bodies[static_cast<std::size_t>(joint.bodyA.Index())]
                                 : nullptr;
        const Body3* bodyB = world.handles.IsAlive(joint.bodyB)
                                 ? &world.bodies[static_cast<std::size_t>(joint.bodyB.Index())]
                                 : nullptr;
        if (bodyA == nullptr || bodyB == nullptr) {
            continue;
        }
        Joint3View view{};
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

void World3::Impl::RemoveJointsForBody(BodyId removedId) noexcept {
    Impl& world = *this;
    for (JointRecord3& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        if (joint.bodyA == removedId || joint.bodyB == removedId) {
            const BodyId survivor = joint.bodyA == removedId ? joint.bodyB : joint.bodyA;
            if (world.handles.IsAlive(survivor)) {
                Body3& other = world.bodies[static_cast<std::size_t>(survivor.Index())];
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

void World3::Impl::PurgeBodyFromCaches(BodyId removedId, std::uint32_t removedIndex) noexcept {
    Impl& world = *this;
    world.previousTouching.erase(
        std::remove_if(world.previousTouching.begin(), world.previousTouching.end(),
                       [removedIndex](const TouchingPair3& pair) noexcept {
                           return pair.indexA == removedIndex || pair.indexB == removedIndex;
                       }),
        world.previousTouching.end());
    world.currentTouching.erase(
        std::remove_if(world.currentTouching.begin(), world.currentTouching.end(),
                       [removedIndex](const TouchingPair3& pair) noexcept {
                           return pair.indexA == removedIndex || pair.indexB == removedIndex;
                       }),
        world.currentTouching.end());
    const std::uint64_t removedValue = removedId.Value();
    world.previousCache.erase(std::remove_if(world.previousCache.begin(), world.previousCache.end(),
                                             [removedValue](const CacheEntry3& entry) noexcept {
                                                 return entry.idAValue == removedValue ||
                                                        entry.idBValue == removedValue;
                                             }),
                              world.previousCache.end());
    world.currentCache.erase(std::remove_if(world.currentCache.begin(), world.currentCache.end(),
                                            [removedValue](const CacheEntry3& entry) noexcept {
                                                return entry.idAValue == removedValue ||
                                                       entry.idBValue == removedValue;
                                            }),
                             world.currentCache.end());
    world.events.erase(std::remove_if(world.events.begin(), world.events.end(),
                                      [removedId](const ContactEvent3& event) noexcept {
                                          return event.bodyA == removedId ||
                                                 event.bodyB == removedId;
                                      }),
                       world.events.end());
    world.contacts.erase(std::remove_if(world.contacts.begin(), world.contacts.end(),
                                        [removedId](const ContactView3& view) noexcept {
                                            return view.bodyA == removedId ||
                                                   view.bodyB == removedId;
                                        }),
                         world.contacts.end());
}

bool World3::Impl::ValidateJointBodies(BodyId a, BodyId b, Joint3Error& error) const noexcept {
    if (!handles.IsAlive(a) || !handles.IsAlive(b)) {
        error = Joint3Error::InvalidBody;
        return false;
    }
    if (a == b) {
        error = Joint3Error::SameBody;
        return false;
    }
    error = Joint3Error::None;
    return true;
}

World3::World3() : impl_(std::make_unique<Impl>()) {}

World3::~World3() = default;

World3::World3(World3&&) noexcept = default;

World3& World3::operator=(World3&&) noexcept = default;

bool World3::SetGravity(const Vec3& gravity) noexcept {
    if (!IsFiniteVec3(gravity)) {
        return false;
    }
    impl_->gravity = gravity;
    return true;
}

Vec3 World3::Gravity() const noexcept {
    return impl_->gravity;
}

Body3Result World3::AddBody(const Body3Def& def) {
    Body3Result result{};
    if (!IsValidShape3(def.shape)) {
        result.error = Body3Error::InvalidShape;
        return result;
    }
    if (!IsValidMaterial(def.material)) {
        result.error = Body3Error::InvalidMaterial;
        return result;
    }
    if (!IsFiniteReal(def.density) || def.density <= 0.0F) {
        result.error = Body3Error::InvalidDensity;
        return result;
    }
    if (!IsFiniteReal(def.linearDamping) || !IsFiniteReal(def.angularDamping) ||
        def.linearDamping < 0.0F || def.angularDamping < 0.0F) {
        result.error = Body3Error::InvalidDamping;
        return result;
    }
    if (!IsFiniteTransform3(def.transform)) {
        result.error = Body3Error::InvalidTransform;
        return result;
    }
    if (!IsFiniteVec3(def.linearVelocity) || !IsFiniteVec3(def.angularVelocity)) {
        result.error = Body3Error::InvalidVelocity;
        return result;
    }

    const MassProperties3Result massResult = ComputeMassProperties(def.shape, def.density);
    if (!massResult.Ok()) {
        result.error = Body3Error::InvalidShape;
        return result;
    }

    const BodyId id = impl_->handles.Acquire();
    if (!id.IsValid()) {
        result.error = Body3Error::HandleExhausted;
        return result;
    }

    const std::size_t index = static_cast<std::size_t>(id.Index());
    impl_->ResizeBodySlots(index + 1U);

    Body3 body{};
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
    body.mass = massResult.properties.mass;
    body.centerOfMass = massResult.properties.centerOfMass;
    body.inertia = massResult.properties.inertia;
    if (def.type == BodyType::Dynamic) {
        body.inverseMass = massResult.properties.inverseMass;
        body.inverseInertia = massResult.properties.inverseInertia;
    } else {
        body.inverseMass = 0.0F;
        body.inverseInertia = Mat3::Zero();
    }
    body.filter = def.filter;
    body.motionQuality = def.motionQuality;
    body.isSensor = def.isSensor;
    body.awake = def.type != BodyType::Static;
    body.active = true;
    UpdateInverseInertiaWorld(body);
    impl_->bodies[index] = body;
    impl_->pseudoLinear[index] = Vec3{};
    impl_->pseudoAngular[index] = Vec3{};
    impl_->sleepTimer[index] = 0.0F;
    impl_->islandAwake[index] = 0U;
    impl_->islandSlow[index] = 0U;
    impl_->islandTimer[index] = 0.0F;
    ++impl_->bodyCount;
    impl_->ReserveForCount(static_cast<std::size_t>(impl_->bodyCount));

    result.id = id;
    return result;
}

bool World3::RemoveBody(BodyId id) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    impl_->RemoveJointsForBody(id);
    impl_->PurgeBodyFromCaches(id, static_cast<std::uint32_t>(index));
    Body3& body = impl_->bodies[index];
    body.active = false;
    body.awake = false;
    body.force = Vec3{};
    body.torque = Vec3{};
    (void)impl_->handles.Release(id);
    if (impl_->bodyCount > 0U) {
        --impl_->bodyCount;
    }
    impl_->sleepTimer[index] = 0.0F;
    impl_->RefreshJointViews();
    return true;
}

bool World3::ContainsBody(BodyId id) const noexcept {
    return impl_->handles.IsAlive(id);
}

std::uint32_t World3::BodyCount() const noexcept {
    return impl_->bodyCount;
}

const Body3* World3::GetBody(BodyId id) const noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return nullptr;
    }
    return &impl_->bodies[static_cast<std::size_t>(id.Index())];
}

bool World3::SetTransform(BodyId id, const Transform3& transform) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteTransform3(transform)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    body.transform = transform;
    UpdateInverseInertiaWorld(body);
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetLinearVelocity(BodyId id, const Vec3& velocity) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(velocity)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (body.type == BodyType::Static) {
        return false;
    }
    body.linearVelocity = velocity;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetAngularVelocity(BodyId id, const Vec3& angularVelocity) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(angularVelocity)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (body.type == BodyType::Static) {
        return false;
    }
    body.angularVelocity = angularVelocity;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetMaterial(BodyId id, const Material& material) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsValidMaterial(material)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    body.material = material;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetFilter(BodyId id, const CollisionFilter& filter) noexcept {
    (void)filter;
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    body.filter = filter;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetSensor(BodyId id, bool isSensor) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    body.isSensor = isSensor;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetMotionQuality(BodyId id, MotionQuality quality) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    body.motionQuality = quality;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::SetBodyAwake(BodyId id, bool awake) noexcept {
    if (!impl_->handles.IsAlive(id)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    if (awake) {
        body.awake = true;
        impl_->sleepTimer[index] = 0.0F;
    } else {
        body.awake = false;
        body.linearVelocity = Vec3{};
        body.angularVelocity = Vec3{};
        body.force = Vec3{};
        body.torque = Vec3{};
        impl_->sleepTimer[index] = kTimeToSleep;
    }
    return true;
}

bool World3::ApplyForce(BodyId id, const Vec3& force) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(force)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.force += force;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::ApplyTorque(BodyId id, const Vec3& torque) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(torque)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.torque += torque;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::ApplyLinearImpulse(BodyId id, const Vec3& impulse) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(impulse)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    body.linearVelocity += impulse * body.inverseMass;
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::ApplyAngularImpulse(BodyId id, const Vec3& impulse) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(impulse)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    ApplyAngularImpulseToBody(body, impulse);
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

bool World3::ApplyImpulseAtPoint(BodyId id, const Vec3& impulse, const Vec3& worldPoint) noexcept {
    if (!impl_->handles.IsAlive(id) || !IsFiniteVec3(impulse) || !IsFiniteVec3(worldPoint)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(id.Index());
    Body3& body = impl_->bodies[index];
    if (!IsDynamic(body)) {
        return false;
    }
    const Vec3 leverArm = worldPoint - WorldCenterOfMass(body);
    ApplyImpulseToBody(body, leverArm, impulse);
    WakeDynamicBody(body, impl_->sleepTimer[index]);
    return true;
}

namespace {

[[nodiscard]] bool ValidateAnchors3(const Vec3& localAnchorA, const Vec3& localAnchorB) noexcept {
    return IsFiniteVec3(localAnchorA) && IsFiniteVec3(localAnchorB);
}

[[nodiscard]] bool ValidateLimitRange3(bool enableLimit, Real lower, Real upper) noexcept {
    if (!IsFiniteReal(lower) || !IsFiniteReal(upper)) {
        return false;
    }
    return !enableLimit || lower <= upper;
}

[[nodiscard]] bool ValidateMotor3(bool enableMotor, Real speed, Real maxForceOrTorque) noexcept {
    if (!IsFiniteReal(speed) || !IsFiniteReal(maxForceOrTorque) || maxForceOrTorque < 0.0F) {
        return false;
    }
    return !enableMotor || maxForceOrTorque >= 0.0F;
}

[[nodiscard]] bool ValidateAxis3(const Vec3& axis) noexcept {
    return IsFiniteVec3(axis) && axis.Length() >= kMinJoint3AxisLength;
}

} // namespace

Joint3Result World3::AddBallSocketJoint(const BallSocketJoint3Def& def) {
    Joint3Result result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors3(def.localAnchorA, def.localAnchorB)) {
        result.error = Joint3Error::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = Joint3Error::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    JointRecord3 record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = Joint3Type::BallSocket;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.referenceOrientation = RelativeOrientation(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();
    result.id = id;
    return result;
}

Joint3Result World3::AddHingeJoint(const HingeJoint3Def& def) {
    Joint3Result result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors3(def.localAnchorA, def.localAnchorB) || !ValidateAxis3(def.localAxisA) ||
        !ValidateLimitRange3(def.enableLimit, def.lowerAngle, def.upperAngle) ||
        !ValidateMotor3(def.enableMotor, def.motorSpeed, def.maxMotorTorque)) {
        result.error = Joint3Error::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = Joint3Error::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    JointRecord3 record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = Joint3Type::Hinge;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.localAxisA = def.localAxisA.NormalizedOrZero();
    record.referenceOrientation = RelativeOrientation(impl_->bodies[indexA], impl_->bodies[indexB]);
    record.enableLimit = def.enableLimit;
    record.lower = def.lowerAngle;
    record.upper = def.upperAngle;
    record.enableMotor = def.enableMotor;
    record.motorSpeed = def.motorSpeed;
    record.maxMotorForceOrTorque = def.maxMotorTorque;
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();
    result.id = id;
    return result;
}

Joint3Result World3::AddSliderJoint(const SliderJoint3Def& def) {
    Joint3Result result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors3(def.localAnchorA, def.localAnchorB) || !ValidateAxis3(def.localAxisA) ||
        !ValidateLimitRange3(def.enableLimit, def.lowerTranslation, def.upperTranslation) ||
        !ValidateMotor3(def.enableMotor, def.motorSpeed, def.maxMotorForce)) {
        result.error = Joint3Error::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = Joint3Error::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    JointRecord3 record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = Joint3Type::Slider;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.localAxisA = def.localAxisA.NormalizedOrZero();
    record.referenceOrientation = RelativeOrientation(impl_->bodies[indexA], impl_->bodies[indexB]);
    record.enableLimit = def.enableLimit;
    record.lower = def.lowerTranslation;
    record.upper = def.upperTranslation;
    record.enableMotor = def.enableMotor;
    record.motorSpeed = def.motorSpeed;
    record.maxMotorForceOrTorque = def.maxMotorForce;
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();
    result.id = id;
    return result;
}

Joint3Result World3::AddDistanceJoint(const DistanceJoint3Def& def) {
    Joint3Result result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors3(def.localAnchorA, def.localAnchorB) || !IsFiniteReal(def.length) ||
        def.length < kMinDistanceJoint3Length) {
        result.error = Joint3Error::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = Joint3Error::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    JointRecord3 record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = Joint3Type::Distance;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.length = def.length;
    record.referenceOrientation = RelativeOrientation(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();
    result.id = id;
    return result;
}

Joint3Result World3::AddFixedJoint(const FixedJoint3Def& def) {
    Joint3Result result{};
    if (!impl_->ValidateJointBodies(def.bodyA, def.bodyB, result.error)) {
        return result;
    }
    if (!ValidateAnchors3(def.localAnchorA, def.localAnchorB)) {
        result.error = Joint3Error::InvalidParameter;
        return result;
    }

    const JointId id = impl_->jointHandles.Acquire();
    if (!id.IsValid()) {
        result.error = Joint3Error::HandleExhausted;
        return result;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    if (impl_->joints.size() <= slot) {
        impl_->joints.resize(slot + 1U);
    }
    impl_->ReserveForJoints(impl_->joints.size());

    const std::size_t indexA = static_cast<std::size_t>(def.bodyA.Index());
    const std::size_t indexB = static_cast<std::size_t>(def.bodyB.Index());
    JointRecord3 record{};
    record.id = id;
    record.bodyA = def.bodyA;
    record.bodyB = def.bodyB;
    record.type = Joint3Type::Fixed;
    record.active = true;
    record.collideConnected = def.collideConnected;
    record.localAnchorA = def.localAnchorA;
    record.localAnchorB = def.localAnchorB;
    record.referenceOrientation = RelativeOrientation(impl_->bodies[indexA], impl_->bodies[indexB]);
    impl_->joints[slot] = record;
    ++impl_->jointCount;

    WakeDynamicBody(impl_->bodies[indexA], impl_->sleepTimer[indexA]);
    WakeDynamicBody(impl_->bodies[indexB], impl_->sleepTimer[indexB]);
    impl_->RefreshJointViews();
    result.id = id;
    return result;
}

bool World3::RemoveJoint(JointId id) noexcept {
    if (!impl_->jointHandles.IsAlive(id)) {
        return false;
    }
    const std::size_t slot = static_cast<std::size_t>(id.Index());
    JointRecord3& joint = impl_->joints[slot];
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

bool World3::ContainsJoint(JointId id) const noexcept {
    return impl_->jointHandles.IsAlive(id);
}

std::uint32_t World3::JointCount() const noexcept {
    return impl_->jointCount;
}

const Joint3View* World3::GetJoint(JointId id) const noexcept {
    impl_->RefreshJointViews();
    for (const Joint3View& view : impl_->jointViews) {
        if (view.id == id) {
            return &view;
        }
    }
    return nullptr;
}

std::span<const Joint3View> World3::Joints() const noexcept {
    impl_->RefreshJointViews();
    return std::span<const Joint3View>(impl_->jointViews.data(), impl_->jointViews.size());
}

namespace {

void PrepareJoint(JointRecord3& joint, const Body3& bodyA, const Body3& bodyB) noexcept {
    joint.worldAnchorA = bodyA.transform.TransformPoint(joint.localAnchorA);
    joint.worldAnchorB = bodyB.transform.TransformPoint(joint.localAnchorB);
    joint.rA = joint.worldAnchorA - WorldCenterOfMass(bodyA);
    joint.rB = joint.worldAnchorB - WorldCenterOfMass(bodyB);
    joint.jointAngle = 0.0F;
    joint.translation = 0.0F;
    joint.limitState = 0;

    switch (joint.type) {
    case Joint3Type::BallSocket:
        (void)InvertPointMassBlock(bodyA, bodyB, joint.rA, joint.rB, joint.pointInverseMass);
        return;
    case Joint3Type::Distance: {
        const Vec3 delta = joint.worldAnchorB - joint.worldAnchorA;
        const Real distance = delta.Length();
        if (distance > kDirectionTolerance) {
            joint.axis = delta / distance;
        } else {
            const Vec3 fallback = bodyA.transform.Rotation().Rotate(Vec3{1.0F, 0.0F, 0.0F});
            joint.axis = fallback.LengthSquared() > 0.0F ? fallback.NormalizedOrZero()
                                                         : Vec3{1.0F, 0.0F, 0.0F};
        }
        const Real k =
            EffectiveMass(joint.rA, joint.axis, bodyA) + EffectiveMass(joint.rB, joint.axis, bodyB);
        joint.massAxis = k > 0.0F ? 1.0F / k : 0.0F;
        return;
    }
    case Joint3Type::Hinge: {
        const Vec3 localAxis = joint.localAxisA;
        joint.axis = bodyA.transform.Rotation().Rotate(localAxis).NormalizedOrZero();
        if (joint.axis.LengthSquared() <= 0.0F) {
            joint.axis = Vec3{1.0F, 0.0F, 0.0F};
        }
        const OrthonormalBasis3 basis = BuildOrthonormalBasis(joint.axis);
        joint.basis1 = basis.tangent;
        joint.basis2 = basis.bitangent;
        (void)InvertPointMassBlock(bodyA, bodyB, joint.rA, joint.rB, joint.pointInverseMass);

        const Mat3 angularSum = bodyA.inverseInertiaWorld + bodyB.inverseInertiaWorld;
        const Real k11 = Dot(joint.basis1, angularSum * joint.basis1);
        const Real k12 = Dot(joint.basis1, angularSum * joint.basis2);
        const Real k22 = Dot(joint.basis2, angularSum * joint.basis2);
        (void)InvertSymmetric2x2(k11, k12, k22, joint.invK11, joint.invK12, joint.invK22);
        const Real axisK = Dot(joint.axis, angularSum * joint.axis);
        joint.massAxis = axisK > 0.0F ? 1.0F / axisK : 0.0F;

        joint.jointAngle = HingeAngle(bodyA, bodyB, joint.referenceOrientation, localAxis);
        if (!joint.enableLimit) {
            joint.limitState = 0;
            joint.lowerImpulse = 0.0F;
            joint.upperImpulse = 0.0F;
        } else if (joint.jointAngle <= joint.lower) {
            joint.limitState = -1;
            joint.upperImpulse = 0.0F;
        } else if (joint.jointAngle >= joint.upper) {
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
    case Joint3Type::Slider: {
        joint.axis = bodyA.transform.Rotation().Rotate(joint.localAxisA).NormalizedOrZero();
        if (joint.axis.LengthSquared() <= 0.0F) {
            joint.axis = Vec3{1.0F, 0.0F, 0.0F};
        }
        const OrthonormalBasis3 basis = BuildOrthonormalBasis(joint.axis);
        joint.basis1 = basis.tangent;
        joint.basis2 = basis.bitangent;
        joint.translation = Dot(joint.worldAnchorB - joint.worldAnchorA, joint.axis);

        const Real k11 =
            Dot(joint.basis1, ApplyPointMassMatrix(bodyA, bodyB, joint.rA, joint.rB, joint.basis1));
        const Real k12 =
            0.5F * (Dot(joint.basis1,
                        ApplyPointMassMatrix(bodyA, bodyB, joint.rA, joint.rB, joint.basis2)) +
                    Dot(joint.basis2,
                        ApplyPointMassMatrix(bodyA, bodyB, joint.rA, joint.rB, joint.basis1)));
        const Real k22 =
            Dot(joint.basis2, ApplyPointMassMatrix(bodyA, bodyB, joint.rA, joint.rB, joint.basis2));
        (void)InvertSymmetric2x2(k11, k12, k22, joint.invK11, joint.invK12, joint.invK22);

        (void)InvertAngularBlock(bodyA, bodyB, joint.angularInverseMass);
        const Real axisK =
            Dot(joint.axis, ApplyPointMassMatrix(bodyA, bodyB, joint.rA, joint.rB, joint.axis));
        joint.massAxis = axisK > 0.0F ? 1.0F / axisK : 0.0F;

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
    case Joint3Type::Fixed:
        (void)InvertPointMassBlock(bodyA, bodyB, joint.rA, joint.rB, joint.pointInverseMass);
        (void)InvertAngularBlock(bodyA, bodyB, joint.angularInverseMass);
        return;
    }
}

void WarmStartJoint(const JointRecord3& joint, Body3& bodyA, Body3& bodyB) noexcept {
    switch (joint.type) {
    case Joint3Type::BallSocket:
        ApplyImpulseToBody(bodyB, joint.rB, joint.pointImpulse);
        ApplyImpulseToBody(bodyA, joint.rA, -joint.pointImpulse);
        return;
    case Joint3Type::Distance: {
        const Vec3 impulse = joint.axis * joint.distanceImpulse;
        ApplyImpulseToBody(bodyB, joint.rB, impulse);
        ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        return;
    }
    case Joint3Type::Hinge: {
        ApplyImpulseToBody(bodyB, joint.rB, joint.pointImpulse);
        ApplyImpulseToBody(bodyA, joint.rA, -joint.pointImpulse);
        const Vec3 lockImpulse =
            joint.basis1 * joint.perpImpulse1 + joint.basis2 * joint.perpImpulse2;
        ApplyAngularImpulseToBody(bodyB, lockImpulse);
        ApplyAngularImpulseToBody(bodyA, -lockImpulse);
        Real axial = joint.motorImpulse;
        if (joint.limitState == -1) {
            axial += joint.lowerImpulse;
        } else if (joint.limitState == 1) {
            axial += joint.upperImpulse;
        }
        const Vec3 axialImpulse = joint.axis * axial;
        ApplyAngularImpulseToBody(bodyB, axialImpulse);
        ApplyAngularImpulseToBody(bodyA, -axialImpulse);
        return;
    }
    case Joint3Type::Slider: {
        Real axial = joint.motorImpulse;
        if (joint.limitState == -1) {
            axial += joint.lowerImpulse;
        } else if (joint.limitState == 1) {
            axial += joint.upperImpulse;
        }
        const Vec3 perpendicular =
            joint.basis1 * joint.perpImpulse1 + joint.basis2 * joint.perpImpulse2;
        const Vec3 impulse = perpendicular + joint.axis * axial;
        ApplyImpulseToBody(bodyB, joint.rB, impulse);
        ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        ApplyAngularImpulseToBody(bodyB, joint.angularImpulse);
        ApplyAngularImpulseToBody(bodyA, -joint.angularImpulse);
        return;
    }
    case Joint3Type::Fixed:
        ApplyImpulseToBody(bodyB, joint.rB, joint.pointImpulse);
        ApplyImpulseToBody(bodyA, joint.rA, -joint.pointImpulse);
        ApplyAngularImpulseToBody(bodyB, joint.angularImpulse);
        ApplyAngularImpulseToBody(bodyA, -joint.angularImpulse);
        return;
    }
}

void SolvePointBlock(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    const Vec3 anchorError = joint.worldAnchorB - joint.worldAnchorA;
    const Vec3 bias =
        -ClampMagnitude(anchorError * (kJointBaumgarte / dt), kJointLinearCorrectionLimit);
    const Vec3 relativeVelocity = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Vec3 delta = joint.pointInverseMass * (bias - relativeVelocity);
    joint.pointImpulse += delta;
    ApplyImpulseToBody(bodyB, joint.rB, delta);
    ApplyImpulseToBody(bodyA, joint.rA, -delta);
}

void SolveAngularBlock(JointRecord3& joint, Body3& bodyA, Body3& bodyB, const Vec3& bias) noexcept {
    const Vec3 relativeVelocity = bodyB.angularVelocity - bodyA.angularVelocity;
    const Vec3 delta = joint.angularInverseMass * (bias - relativeVelocity);
    joint.angularImpulse += delta;
    ApplyAngularImpulseToBody(bodyB, delta);
    ApplyAngularImpulseToBody(bodyA, -delta);
}

void SolveDistanceJoint(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    if (joint.massAxis <= 0.0F) {
        return;
    }
    const Real error = (joint.worldAnchorB - joint.worldAnchorA).Length() - joint.length;
    const Real bias = -ClampSymmetric(kJointBaumgarte * error / dt, kJointLinearCorrectionLimit);
    const Vec3 relativeVelocity = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Real delta = (bias - Dot(relativeVelocity, joint.axis)) * joint.massAxis;
    joint.distanceImpulse += delta;
    const Vec3 impulse = joint.axis * delta;
    ApplyImpulseToBody(bodyB, joint.rB, impulse);
    ApplyImpulseToBody(bodyA, joint.rA, -impulse);
}

void SolveHingeJoint(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    SolvePointBlock(joint, bodyA, bodyB, dt);

    // Lock the two axes perpendicular to the hinge axis.
    const Vec3 errorWorld = RelativeRotationErrorWorld(bodyA, bodyB, joint.referenceOrientation);
    const Vec3 lockBias =
        -ClampMagnitude(errorWorld * (kJointBaumgarte / dt), kJointAngularCorrectionLimit);
    const Vec3 relativeAngularVelocity = bodyB.angularVelocity - bodyA.angularVelocity;
    const Real rhs1 = Dot(lockBias - relativeAngularVelocity, joint.basis1);
    const Real rhs2 = Dot(lockBias - relativeAngularVelocity, joint.basis2);
    const Real delta1 = joint.invK11 * rhs1 + joint.invK12 * rhs2;
    const Real delta2 = joint.invK12 * rhs1 + joint.invK22 * rhs2;
    joint.perpImpulse1 += delta1;
    joint.perpImpulse2 += delta2;
    const Vec3 lockImpulse = joint.basis1 * delta1 + joint.basis2 * delta2;
    ApplyAngularImpulseToBody(bodyB, lockImpulse);
    ApplyAngularImpulseToBody(bodyA, -lockImpulse);

    if (joint.massAxis <= 0.0F) {
        return;
    }
    if (joint.enableMotor && joint.maxMotorForceOrTorque > 0.0F) {
        const Real axisVelocity = Dot(bodyB.angularVelocity - bodyA.angularVelocity, joint.axis);
        Real delta = (joint.motorSpeed - axisVelocity) * joint.massAxis;
        const Real maxImpulse = joint.maxMotorForceOrTorque * dt;
        const Real newImpulse = std::clamp(joint.motorImpulse + delta, -maxImpulse, maxImpulse);
        delta = newImpulse - joint.motorImpulse;
        joint.motorImpulse = newImpulse;
        const Vec3 impulse = joint.axis * delta;
        ApplyAngularImpulseToBody(bodyB, impulse);
        ApplyAngularImpulseToBody(bodyA, -impulse);
    }
    if (joint.enableLimit) {
        const Real axisVelocity = Dot(bodyB.angularVelocity - bodyA.angularVelocity, joint.axis);
        if (joint.limitState == -1) {
            Real bias = kJointBaumgarte * (joint.lower - joint.jointAngle) / dt;
            bias = ClampSymmetric(bias, kJointAngularCorrectionLimit);
            Real delta = (bias - axisVelocity) * joint.massAxis;
            const Real newImpulse = std::max(0.0F, joint.lowerImpulse + delta);
            delta = newImpulse - joint.lowerImpulse;
            joint.lowerImpulse = newImpulse;
            const Vec3 impulse = joint.axis * delta;
            ApplyAngularImpulseToBody(bodyB, impulse);
            ApplyAngularImpulseToBody(bodyA, -impulse);
        } else if (joint.limitState == 1) {
            Real bias = -kJointBaumgarte * (joint.jointAngle - joint.upper) / dt;
            bias = ClampSymmetric(bias, kJointAngularCorrectionLimit);
            Real delta = (bias - axisVelocity) * joint.massAxis;
            const Real newImpulse = std::min(0.0F, joint.upperImpulse + delta);
            delta = newImpulse - joint.upperImpulse;
            joint.upperImpulse = newImpulse;
            const Vec3 impulse = joint.axis * delta;
            ApplyAngularImpulseToBody(bodyB, impulse);
            ApplyAngularImpulseToBody(bodyA, -impulse);
        }
    }
}

void SolveSliderJoint(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    // Axial motor and limits.
    if (joint.massAxis > 0.0F) {
        if (joint.enableMotor && joint.maxMotorForceOrTorque > 0.0F) {
            const Vec3 relativeVelocity =
                PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
            const Real axialVelocity = Dot(relativeVelocity, joint.axis);
            Real delta = (joint.motorSpeed - axialVelocity) * joint.massAxis;
            const Real maxImpulse = joint.maxMotorForceOrTorque * dt;
            const Real newImpulse = std::clamp(joint.motorImpulse + delta, -maxImpulse, maxImpulse);
            delta = newImpulse - joint.motorImpulse;
            joint.motorImpulse = newImpulse;
            const Vec3 impulse = joint.axis * delta;
            ApplyImpulseToBody(bodyB, joint.rB, impulse);
            ApplyImpulseToBody(bodyA, joint.rA, -impulse);
        }
        if (joint.enableLimit) {
            const Vec3 relativeVelocity =
                PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
            const Real axialVelocity = Dot(relativeVelocity, joint.axis);
            if (joint.limitState == -1) {
                Real bias = kJointBaumgarte * (joint.lower - joint.translation) / dt;
                bias = ClampSymmetric(bias, kJointLinearCorrectionLimit);
                Real delta = (bias - axialVelocity) * joint.massAxis;
                const Real newImpulse = std::max(0.0F, joint.lowerImpulse + delta);
                delta = newImpulse - joint.lowerImpulse;
                joint.lowerImpulse = newImpulse;
                const Vec3 impulse = joint.axis * delta;
                ApplyImpulseToBody(bodyB, joint.rB, impulse);
                ApplyImpulseToBody(bodyA, joint.rA, -impulse);
            } else if (joint.limitState == 1) {
                Real bias = -kJointBaumgarte * (joint.translation - joint.upper) / dt;
                bias = ClampSymmetric(bias, kJointLinearCorrectionLimit);
                Real delta = (bias - axialVelocity) * joint.massAxis;
                const Real newImpulse = std::min(0.0F, joint.upperImpulse + delta);
                delta = newImpulse - joint.upperImpulse;
                joint.upperImpulse = newImpulse;
                const Vec3 impulse = joint.axis * delta;
                ApplyImpulseToBody(bodyB, joint.rB, impulse);
                ApplyImpulseToBody(bodyA, joint.rA, -impulse);
            }
        }
    }

    // Perpendicular translation block.
    const Vec3 anchorError = joint.worldAnchorB - joint.worldAnchorA;
    const Vec3 relativeVelocity = PointVelocity(bodyB, joint.rB) - PointVelocity(bodyA, joint.rA);
    const Real error1 = Dot(anchorError, joint.basis1);
    const Real error2 = Dot(anchorError, joint.basis2);
    const Real bias1 = ClampSymmetric(-kJointBaumgarte * error1 / dt, kJointLinearCorrectionLimit);
    const Real bias2 = ClampSymmetric(-kJointBaumgarte * error2 / dt, kJointLinearCorrectionLimit);
    const Real rhs1 = bias1 - Dot(relativeVelocity, joint.basis1);
    const Real rhs2 = bias2 - Dot(relativeVelocity, joint.basis2);
    const Real delta1 = joint.invK11 * rhs1 + joint.invK12 * rhs2;
    const Real delta2 = joint.invK12 * rhs1 + joint.invK22 * rhs2;
    joint.perpImpulse1 += delta1;
    joint.perpImpulse2 += delta2;
    const Vec3 perpendicularImpulse = joint.basis1 * delta1 + joint.basis2 * delta2;
    ApplyImpulseToBody(bodyB, joint.rB, perpendicularImpulse);
    ApplyImpulseToBody(bodyA, joint.rA, -perpendicularImpulse);

    // Lock relative rotation completely.
    const Vec3 errorWorld = RelativeRotationErrorWorld(bodyA, bodyB, joint.referenceOrientation);
    const Vec3 angularBias =
        -ClampMagnitude(errorWorld * (kJointBaumgarte / dt), kJointAngularCorrectionLimit);
    SolveAngularBlock(joint, bodyA, bodyB, angularBias);
}

void SolveFixedJoint(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    SolvePointBlock(joint, bodyA, bodyB, dt);
    const Vec3 errorWorld = RelativeRotationErrorWorld(bodyA, bodyB, joint.referenceOrientation);
    const Vec3 angularBias =
        -ClampMagnitude(errorWorld * (kJointBaumgarte / dt), kJointAngularCorrectionLimit);
    SolveAngularBlock(joint, bodyA, bodyB, angularBias);
}

void SolveJointVelocity(JointRecord3& joint, Body3& bodyA, Body3& bodyB, Real dt) noexcept {
    switch (joint.type) {
    case Joint3Type::BallSocket:
        SolvePointBlock(joint, bodyA, bodyB, dt);
        return;
    case Joint3Type::Distance:
        SolveDistanceJoint(joint, bodyA, bodyB, dt);
        return;
    case Joint3Type::Hinge:
        SolveHingeJoint(joint, bodyA, bodyB, dt);
        return;
    case Joint3Type::Slider:
        SolveSliderJoint(joint, bodyA, bodyB, dt);
        return;
    case Joint3Type::Fixed:
        SolveFixedJoint(joint, bodyA, bodyB, dt);
        return;
    }
}

[[nodiscard]] bool JointIsActive(const JointRecord3&, const Body3& bodyA,
                                 const Body3& bodyB) noexcept {
    return (IsDynamic(bodyA) && bodyA.awake) || (IsDynamic(bodyB) && bodyB.awake);
}

} // namespace

bool World3::Step(Real fixedDt) noexcept {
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
    for (const Body3& body : world.bodies) {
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
        for (const Body3& body : world.bodies) {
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

    std::fill(world.pseudoLinear.begin(), world.pseudoLinear.end(), Vec3{});
    std::fill(world.pseudoAngular.begin(), world.pseudoAngular.end(), Vec3{});

    const auto applyForceIntegration = [&world, fixedDt](Body3& body) noexcept {
        const Vec3 linearAcceleration = world.gravity + body.force * body.inverseMass;
        body.linearVelocity += linearAcceleration * fixedDt;
        const Vec3 angularAcceleration = body.inverseInertiaWorld * body.torque;
        body.angularVelocity += angularAcceleration * fixedDt;
        body.linearVelocity = body.linearVelocity / (1.0F + body.linearDamping * fixedDt);
        body.angularVelocity = body.angularVelocity / (1.0F + body.angularDamping * fixedDt);
    };

    // Snapshot awake state so bodies woken later in the step still receive
    // this step's external forces exactly once.
    for (std::size_t i = 0U; i < world.bodies.size(); ++i) {
        const Body3& body = world.bodies[i];
        world.wasAwake[i] = (body.active && IsDynamic(body) && body.awake) ? 1U : 0U;
    }

    for (Body3& body : world.bodies) {
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        applyForceIntegration(body);
    }

    // Rebuild broadphase proxies from current transforms.
    world.broadphase.Clear();
    for (std::size_t i = 0U; i < world.bodies.size(); ++i) {
        const Body3& body = world.bodies[i];
        if (!body.active) {
            continue;
        }
        const AABB3 aabb = ComputeWorldAabb(body.shape, body.transform);
        (void)world.broadphase.AddProxy(static_cast<std::uint32_t>(i), aabb);
    }
    world.broadphase.ComputePairs(world.pairs);
    world.stats.broadphasePairs = static_cast<std::uint32_t>(world.pairs.size());

    world.blockedPairs.clear();
    for (const JointRecord3& joint : world.joints) {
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
    for (const JointRecord3& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
        const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
        if (indexA >= world.bodies.size() || indexB >= world.bodies.size()) {
            continue;
        }
        Body3& bodyA = world.bodies[indexA];
        Body3& bodyB = world.bodies[indexB];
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
        Body3& bodyA = world.bodies[indexA];
        Body3& bodyB = world.bodies[indexB];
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

        const ContactManifold3 manifold =
            Collide(bodyA.shape, bodyA.transform, bodyB.shape, bodyB.transform);
        if (!manifold.IsTouching()) {
            continue;
        }

        const bool isSensor = bodyA.isSensor || bodyB.isSensor;
        if (!isSensor) {
            world.contacts.push_back(ContactView3{bodyA.id, bodyB.id, manifold});
        }
        world.currentTouching.push_back(TouchingPair3{pair.first, pair.second, isSensor});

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

        ContactConstraint3 constraint{};
        constraint.indexA = pair.first;
        constraint.indexB = pair.second;
        constraint.idAValue = bodyA.id.Value();
        constraint.idBValue = bodyB.id.Value();
        const OrthonormalBasis3 basis = BuildOrthonormalBasis(manifold.normal);
        constraint.normal = basis.normal;
        constraint.tangent1 = basis.tangent;
        constraint.tangent2 = basis.bitangent;
        constraint.friction = MixFriction(bodyA.material, bodyB.material);
        constraint.restitution = MixRestitution(bodyA.material, bodyB.material);
        constraint.pointCount = manifold.pointCount;

        const Vec3 comA = WorldCenterOfMass(bodyA);
        const Vec3 comB = WorldCenterOfMass(bodyB);
        for (std::uint8_t i = 0U; i < manifold.pointCount && i < kMaxManifoldPoints3; ++i) {
            const ContactPoint3& source = manifold.points[i];
            PointConstraint3& point = constraint.points[i];
            point.position = source.position;
            point.localPointA = bodyA.transform.InverseTransformPoint(source.position);
            point.localPointB = bodyB.transform.InverseTransformPoint(source.position);
            point.penetration = source.penetration;
            constraint.rA[i] = source.position - comA;
            constraint.rB[i] = source.position - comB;

            const Real normalK = EffectiveMass(constraint.rA[i], constraint.normal, bodyA) +
                                 EffectiveMass(constraint.rB[i], constraint.normal, bodyB);
            const Real tangentK1 = EffectiveMass(constraint.rA[i], constraint.tangent1, bodyA) +
                                   EffectiveMass(constraint.rB[i], constraint.tangent1, bodyB);
            const Real tangentK2 = EffectiveMass(constraint.rA[i], constraint.tangent2, bodyA) +
                                   EffectiveMass(constraint.rB[i], constraint.tangent2, bodyB);
            point.normalMass = normalK > 0.0F ? 1.0F / normalK : 0.0F;
            point.tangentMass1 = tangentK1 > 0.0F ? 1.0F / tangentK1 : 0.0F;
            point.tangentMass2 = tangentK2 > 0.0F ? 1.0F / tangentK2 : 0.0F;

            const Vec3 relativeVelocity =
                PointVelocity(bodyB, constraint.rB[i]) - PointVelocity(bodyA, constraint.rA[i]);
            const Real normalVelocity = Dot(relativeVelocity, constraint.normal);
            point.restitutionBias = normalVelocity < -kRestitutionVelocityThreshold
                                        ? -constraint.restitution * normalVelocity
                                        : 0.0F;

            const CacheEntry3* cached =
                FindCacheEntry(world.previousCache, constraint.idAValue, constraint.idBValue,
                               point.localPointA, point.localPointB);
            if (cached != nullptr) {
                point.normalImpulse = cached->normalImpulse;
                point.tangentImpulse1 = cached->tangentImpulse1;
                point.tangentImpulse2 = cached->tangentImpulse2;
            }
        }
        world.constraints.push_back(constraint);
        world.stats.contactConstraints += manifold.pointCount;
    }

    // Deterministic contact begin/end events in ascending pair order.
    {
        std::size_t previousIndex = 0U;
        std::size_t currentIndex = 0U;
        const auto emit = [&world](ContactEventType type, const TouchingPair3& pair) {
            if (pair.indexA >= world.bodies.size() || pair.indexB >= world.bodies.size()) {
                return;
            }
            const Body3& bodyA = world.bodies[pair.indexA];
            const Body3& bodyB = world.bodies[pair.indexB];
            if (!bodyA.active || !bodyB.active) {
                return;
            }
            world.events.push_back(ContactEvent3{type, bodyA.id, bodyB.id, pair.isSensor});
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
            const TouchingPair3& previous = world.previousTouching[previousIndex];
            const TouchingPair3& current = world.currentTouching[currentIndex];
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
        const Body3& body = world.bodies[i];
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

    for (const ContactConstraint3& constraint : world.constraints) {
        unite(constraint.indexA, constraint.indexB);
    }
    for (const JointRecord3& joint : world.joints) {
        if (!joint.active) {
            continue;
        }
        unite(joint.bodyA.Index(), joint.bodyB.Index());
    }

    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body3& body = world.bodies[i];
        if (!body.active || !IsDynamic(body)) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        if (body.awake) {
            world.islandAwake[root] = 1U;
        }
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        Body3& body = world.bodies[i];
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
        Body3& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake || world.wasAwake[i] != 0U) {
            continue;
        }
        applyForceIntegration(body);
    }

    const auto contactActive = [&world](const ContactConstraint3& constraint) noexcept {
        const Body3& bodyA = world.bodies[constraint.indexA];
        const Body3& bodyB = world.bodies[constraint.indexB];
        return (IsDynamic(bodyA) && bodyA.awake) || (IsDynamic(bodyB) && bodyB.awake);
    };
    const auto jointActive = [&world](const JointRecord3& joint) noexcept {
        const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
        const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
        if (indexA >= world.bodies.size() || indexB >= world.bodies.size()) {
            return false;
        }
        return JointIsActive(joint, world.bodies[indexA], world.bodies[indexB]);
    };

    const auto applyConstraintImpulse = [&world](const ContactConstraint3& constraint,
                                                 std::uint8_t pointIndex,
                                                 const Vec3& impulse) noexcept {
        Body3& bodyA = world.bodies[constraint.indexA];
        Body3& bodyB = world.bodies[constraint.indexB];
        ApplyImpulseToBody(bodyB, constraint.rB[pointIndex], impulse);
        ApplyImpulseToBody(bodyA, constraint.rA[pointIndex], -impulse);
    };
    const auto applyPseudoImpulse = [&world](const ContactConstraint3& constraint,
                                             std::uint8_t pointIndex,
                                             const Vec3& impulse) noexcept {
        Body3& bodyA = world.bodies[constraint.indexA];
        Body3& bodyB = world.bodies[constraint.indexB];
        ApplyPseudoImpulseToVelocity(bodyB, constraint.rB[pointIndex], impulse,
                                     world.pseudoLinear[constraint.indexB],
                                     world.pseudoAngular[constraint.indexB]);
        ApplyPseudoImpulseToVelocity(bodyA, constraint.rA[pointIndex], -impulse,
                                     world.pseudoLinear[constraint.indexA],
                                     world.pseudoAngular[constraint.indexA]);
    };

    bool anyActiveConstraint = false;
    std::uint32_t solvedContactConstraints = 0U;
    for (const ContactConstraint3& constraint : world.constraints) {
        if (contactActive(constraint)) {
            anyActiveConstraint = true;
            solvedContactConstraints += constraint.pointCount;
        }
    }
    bool anyActiveJoint = false;
    for (JointRecord3& joint : world.joints) {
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
        for (ContactConstraint3& constraint : world.constraints) {
            if (!contactActive(constraint)) {
                continue;
            }
            for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                const PointConstraint3& point = constraint.points[i];
                const Vec3 impulse = constraint.normal * point.normalImpulse +
                                     constraint.tangent1 * point.tangentImpulse1 +
                                     constraint.tangent2 * point.tangentImpulse2;
                applyConstraintImpulse(constraint, i, impulse);
            }
        }
        for (JointRecord3& joint : world.joints) {
            if (!joint.active || !jointActive(joint)) {
                continue;
            }
            const std::size_t indexA = static_cast<std::size_t>(joint.bodyA.Index());
            const std::size_t indexB = static_cast<std::size_t>(joint.bodyB.Index());
            WarmStartJoint(joint, world.bodies[indexA], world.bodies[indexB]);
        }

        for (int iteration = 0; iteration < kVelocityIterations3D; ++iteration) {
            for (ContactConstraint3& constraint : world.constraints) {
                if (!contactActive(constraint)) {
                    continue;
                }
                Body3& bodyA = world.bodies[constraint.indexA];
                Body3& bodyB = world.bodies[constraint.indexB];
                for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                    PointConstraint3& point = constraint.points[i];
                    if (point.normalMass <= 0.0F && point.tangentMass1 <= 0.0F &&
                        point.tangentMass2 <= 0.0F) {
                        continue;
                    }
                    Vec3 relativeVelocity = PointVelocity(bodyB, constraint.rB[i]) -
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
                    const Real tangentVelocity1 = Dot(relativeVelocity, constraint.tangent1);
                    const Real tangentDelta1 = -tangentVelocity1 * point.tangentMass1;
                    const Real maxFriction = constraint.friction * point.normalImpulse;
                    const Real newTangentImpulse1 = std::clamp(
                        point.tangentImpulse1 + tangentDelta1, -maxFriction, maxFriction);
                    const Real appliedTangent1 = newTangentImpulse1 - point.tangentImpulse1;
                    point.tangentImpulse1 = newTangentImpulse1;
                    applyConstraintImpulse(constraint, i, constraint.tangent1 * appliedTangent1);

                    relativeVelocity = PointVelocity(bodyB, constraint.rB[i]) -
                                       PointVelocity(bodyA, constraint.rA[i]);
                    const Real tangentVelocity2 = Dot(relativeVelocity, constraint.tangent2);
                    const Real tangentDelta2 = -tangentVelocity2 * point.tangentMass2;
                    const Real newTangentImpulse2 = std::clamp(
                        point.tangentImpulse2 + tangentDelta2, -maxFriction, maxFriction);
                    const Real appliedTangent2 = newTangentImpulse2 - point.tangentImpulse2;
                    point.tangentImpulse2 = newTangentImpulse2;
                    applyConstraintImpulse(constraint, i, constraint.tangent2 * appliedTangent2);
                }
            }
            for (JointRecord3& joint : world.joints) {
                if (!joint.active || !jointActive(joint)) {
                    continue;
                }
                Body3& bodyA = world.bodies[static_cast<std::size_t>(joint.bodyA.Index())];
                Body3& bodyB = world.bodies[static_cast<std::size_t>(joint.bodyB.Index())];
                SolveJointVelocity(joint, bodyA, bodyB, fixedDt);
            }
            ++solverIterations;
        }
    }

    // Semi-implicit Euler position integration with solved velocities. When
    // translational CCD predicts an impact, every moving body advances only to
    // the earliest swept fraction so both members arrive in contact and the
    // next step's narrowphase/solver resolves the response. Rotation uses the
    // same fraction; without an impact the fraction is 1.
    const Real ccdFraction = world.ComputeCcdFraction(fixedDt);
    for (Body3& body : world.bodies) {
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
            for (ContactConstraint3& constraint : world.constraints) {
                if (!contactActive(constraint)) {
                    continue;
                }
                for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
                    PointConstraint3& point = constraint.points[i];
                    if (point.normalMass <= 0.0F) {
                        continue;
                    }
                    const Real error = std::max(0.0F, point.penetration - kLinearSlop);
                    const Real correctionBias =
                        std::min(kBaumgarte * error / fixedDt, kMaxCorrectionVelocity);
                    const Vec3 pseudoVelocityA =
                        world.pseudoLinear[constraint.indexA] +
                        Cross(world.pseudoAngular[constraint.indexA], constraint.rA[i]);
                    const Vec3 pseudoVelocityB =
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

        for (std::size_t slot = 0U; slot < world.bodies.size(); ++slot) {
            Body3& body = world.bodies[slot];
            if (!body.active || !IsDynamic(body) || !body.awake) {
                continue;
            }
            IntegrateTransform(body, world.pseudoLinear[slot], world.pseudoAngular[slot], fixedDt);
        }
    }

    // Save warm-start impulses for contacts solved this step.
    for (const ContactConstraint3& constraint : world.constraints) {
        if (!contactActive(constraint)) {
            continue;
        }
        for (std::uint8_t i = 0U; i < constraint.pointCount; ++i) {
            CacheEntry3 entry{};
            entry.idAValue = constraint.idAValue;
            entry.idBValue = constraint.idBValue;
            entry.pointIndex = i;
            entry.localPointA = constraint.points[i].localPointA;
            entry.localPointB = constraint.points[i].localPointB;
            entry.normalImpulse = constraint.points[i].normalImpulse;
            entry.tangentImpulse1 = constraint.points[i].tangentImpulse1;
            entry.tangentImpulse2 = constraint.points[i].tangentImpulse2;
            world.currentCache.push_back(entry);
        }
    }
    std::sort(world.currentCache.begin(), world.currentCache.end(),
              [](const CacheEntry3& a, const CacheEntry3& b) noexcept {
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
    const Real angularToleranceSquared = kAngularSleepTolerance * kAngularSleepTolerance;
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body3& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        world.islandSlow[root] = 1U;
        world.islandTimer[root] = std::numeric_limits<Real>::max();
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body3& body = world.bodies[i];
        if (!body.active || !IsDynamic(body) || !body.awake) {
            continue;
        }
        const std::uint32_t root = findRoot(static_cast<std::uint32_t>(i));
        const bool slow = body.linearVelocity.LengthSquared() <= linearToleranceSquared &&
                          body.angularVelocity.LengthSquared() <= angularToleranceSquared;
        if (!slow) {
            world.islandSlow[root] = 0U;
        }
    }
    for (std::size_t i = 0U; i < slotCount; ++i) {
        const Body3& body = world.bodies[i];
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
        Body3& body = world.bodies[i];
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
            body.linearVelocity = Vec3{};
            body.angularVelocity = Vec3{};
            body.force = Vec3{};
            body.torque = Vec3{};
            world.sleepTimer[i] = 0.0F;
        } else {
            world.sleepTimer[i] = timer;
        }
    }

    // Clear per-step forces and counters.
    for (Body3& body : world.bodies) {
        if (!body.active) {
            continue;
        }
        body.force = Vec3{};
        body.torque = Vec3{};
    }
    world.stats.awakeBodies = 0U;
    world.stats.sleepingBodies = 0U;
    for (const Body3& body : world.bodies) {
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

[[nodiscard]] Vec3 TransformDirectionNormalized(const Transform3& transform,
                                                const Vec3& direction) noexcept {
    return transform.TransformVector(direction).NormalizedOrZero();
}

[[nodiscard]] bool RaySphere(const Body3& body, const Vec3& origin, const Vec3& direction,
                             Real maxDistance, RayCastHit3& hit) noexcept {
    const Vec3 center = body.transform.Translation();
    const Real radius = body.shape.sphere.radius;
    const Vec3 offset = origin - center;
    if (offset.LengthSquared() <= radius * radius) {
        hit.body = body.id;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }
    const Real b = Dot(offset, direction);
    const Real c = offset.LengthSquared() - radius * radius;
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
    const Vec3 point = origin + direction * t;
    Vec3 normal = (point - center).NormalizedOrZero();
    if (normal.LengthSquared() <= 0.0F) {
        normal = -direction;
    }
    hit.body = body.id;
    hit.point = point;
    hit.normal = normal;
    hit.distance = t;
    return true;
}

[[nodiscard]] bool RayBox(const Body3& body, const Vec3& origin, const Vec3& direction,
                          Real maxDistance, RayCastHit3& hit) noexcept {
    const Vec3 localOrigin = body.transform.InverseTransformPoint(origin);
    const Vec3 localDirection = body.transform.InverseTransformVector(direction).NormalizedOrZero();
    if (localDirection.LengthSquared() <= 0.0F) {
        return false;
    }
    const Vec3 halfExtents = body.shape.box.halfExtents;
    const Vec3 originAbs{std::fabs(localOrigin.x), std::fabs(localOrigin.y),
                         std::fabs(localOrigin.z)};
    if (originAbs.x <= halfExtents.x + kShapeInsideTolerance &&
        originAbs.y <= halfExtents.y + kShapeInsideTolerance &&
        originAbs.z <= halfExtents.z + kShapeInsideTolerance) {
        hit.body = body.id;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }

    Real tMin = 0.0F;
    Real tMax = maxDistance;
    Vec3 localNormal{};
    for (int axis = 0; axis < 3; ++axis) {
        const Real o = axis == 0 ? localOrigin.x : (axis == 1 ? localOrigin.y : localOrigin.z);
        const Real d =
            axis == 0 ? localDirection.x : (axis == 1 ? localDirection.y : localDirection.z);
        const Real h = axis == 0 ? halfExtents.x : (axis == 1 ? halfExtents.y : halfExtents.z);
        if (std::fabs(d) <= kDirectionTolerance) {
            if (o < -h || o > h) {
                return false;
            }
            continue;
        }
        Real t1 = (-h - o) / d;
        Real t2 = (h - o) / d;
        const Real enterSign = d > 0.0F ? -1.0F : 1.0F;
        if (t1 > t2) {
            const Real swap = t1;
            t1 = t2;
            t2 = swap;
        }
        if (t1 > tMin) {
            tMin = t1;
            localNormal =
                axis == 0 ? Vec3{enterSign, 0.0F, 0.0F}
                          : (axis == 1 ? Vec3{0.0F, enterSign, 0.0F} : Vec3{0.0F, 0.0F, enterSign});
        }
        if (t2 < tMax) {
            tMax = t2;
        }
        if (tMin > tMax) {
            return false;
        }
    }
    if (tMin < 0.0F || tMin > maxDistance || tMax < 0.0F || localNormal.LengthSquared() <= 0.0F) {
        return false;
    }
    Vec3 worldNormal = TransformDirectionNormalized(body.transform, localNormal);
    if (worldNormal.LengthSquared() <= 0.0F) {
        worldNormal = -direction;
    }
    hit.body = body.id;
    hit.point = origin + direction * tMin;
    hit.normal = worldNormal;
    hit.distance = tMin;
    return true;
}

[[nodiscard]] bool RayCapsule(const Body3& body, const Vec3& origin, const Vec3& direction,
                              Real maxDistance, RayCastHit3& hit) noexcept {
    const Vec3 localOrigin = body.transform.InverseTransformPoint(origin);
    const Vec3 localDirection = body.transform.InverseTransformVector(direction).NormalizedOrZero();
    if (localDirection.LengthSquared() <= 0.0F) {
        return false;
    }
    const Real radius = body.shape.capsule.radius;
    const Real halfHeight = body.shape.capsule.halfHeight;

    // Inside test against the capsule segment.
    const Real clampedY = std::clamp(localOrigin.y, -halfHeight, halfHeight);
    const Vec3 toSegment = localOrigin - Vec3{0.0F, clampedY, 0.0F};
    if (toSegment.LengthSquared() <= radius * radius) {
        hit.body = body.id;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }

    bool found = false;
    Real bestT = maxDistance;
    Vec3 bestNormal{};

    const auto considerSphere = [&](const Vec3& center) {
        const Vec3 offset = localOrigin - center;
        const Real b = Dot(offset, localDirection);
        const Real c = offset.LengthSquared() - radius * radius;
        const Real discriminant = b * b - c;
        if (discriminant < 0.0F) {
            return;
        }
        const Real root = std::sqrt(discriminant);
        Real t = -b - root;
        if (t < 0.0F) {
            t = -b + root;
        }
        if (t < 0.0F || t > bestT) {
            return;
        }
        const Vec3 localPoint = localOrigin + localDirection * t;
        Vec3 localNormal = (localPoint - center).NormalizedOrZero();
        if (localNormal.LengthSquared() <= 0.0F) {
            localNormal = -localDirection;
        }
        found = true;
        bestT = t;
        bestNormal = localNormal;
    };

    considerSphere(Vec3{0.0F, halfHeight, 0.0F});
    considerSphere(Vec3{0.0F, -halfHeight, 0.0F});

    const Real a = localDirection.x * localDirection.x + localDirection.z * localDirection.z;
    if (a > kDirectionTolerance * kDirectionTolerance) {
        const Real b = 2.0F * (localOrigin.x * localDirection.x + localOrigin.z * localDirection.z);
        const Real c =
            localOrigin.x * localOrigin.x + localOrigin.z * localOrigin.z - radius * radius;
        const Real discriminant = b * b - 4.0F * a * c;
        if (discriminant >= 0.0F) {
            const Real root = std::sqrt(discriminant);
            const Real invDenominator = 1.0F / (2.0F * a);
            const Real roots[2] = {(-b - root) * invDenominator, (-b + root) * invDenominator};
            for (const Real t : roots) {
                if (t < 0.0F || t > bestT) {
                    continue;
                }
                const Vec3 localPoint = localOrigin + localDirection * t;
                if (localPoint.y < -halfHeight || localPoint.y > halfHeight) {
                    continue;
                }
                Vec3 localNormal{localPoint.x, 0.0F, localPoint.z};
                localNormal = localNormal.NormalizedOrZero();
                if (localNormal.LengthSquared() <= 0.0F) {
                    localNormal =
                        Vec3{-localDirection.x, 0.0F, -localDirection.z}.NormalizedOrZero();
                }
                if (localNormal.LengthSquared() <= 0.0F) {
                    localNormal = -localDirection;
                }
                found = true;
                bestT = t;
                bestNormal = localNormal;
            }
        }
    }

    if (!found) {
        return false;
    }
    Vec3 worldNormal = TransformDirectionNormalized(body.transform, bestNormal);
    if (worldNormal.LengthSquared() <= 0.0F) {
        worldNormal = -direction;
    }
    hit.body = body.id;
    hit.point = origin + direction * bestT;
    hit.normal = worldNormal;
    hit.distance = bestT;
    return true;
}

[[nodiscard]] bool HullFaceNormal(const ConvexHull& hull, const HullFace3& face, Vec3& outNormal,
                                  Real& outOffset) noexcept {
    const Vec3& a = hull.vertices[face.a];
    const Vec3& b = hull.vertices[face.b];
    const Vec3& c = hull.vertices[face.c];
    const Vec3 normal = Cross(b - a, c - a).NormalizedOrZero();
    if (normal.LengthSquared() <= 0.0F) {
        return false;
    }
    outNormal = normal;
    outOffset = Dot(normal, a);
    return true;
}

[[nodiscard]] bool RayHull(const Body3& body, const Vec3& origin, const Vec3& direction,
                           Real maxDistance, RayCastHit3& hit) noexcept {
    const ConvexHull& hull = body.shape.hull;
    const Vec3 localOrigin = body.transform.InverseTransformPoint(origin);
    const Vec3 localDirection = body.transform.InverseTransformVector(direction).NormalizedOrZero();
    if (localDirection.LengthSquared() <= 0.0F) {
        return false;
    }

    bool inside = true;
    for (std::size_t i = 0U; i < hull.faceCount; ++i) {
        Vec3 normal{};
        Real offset = 0.0F;
        if (!HullFaceNormal(hull, hull.faces[i], normal, offset)) {
            continue;
        }
        if (Dot(normal, localOrigin) > offset + kShapeInsideTolerance) {
            inside = false;
            break;
        }
    }
    if (inside) {
        hit.body = body.id;
        hit.point = origin;
        hit.normal = -direction;
        hit.distance = 0.0F;
        return true;
    }

    Real enter = 0.0F;
    Real exit = maxDistance;
    Vec3 enterNormal{};
    bool hasEnterNormal = false;
    for (std::size_t i = 0U; i < hull.faceCount; ++i) {
        Vec3 normal{};
        Real offset = 0.0F;
        if (!HullFaceNormal(hull, hull.faces[i], normal, offset)) {
            continue;
        }
        const Real denominator = Dot(normal, localDirection);
        const Real distance = Dot(normal, localOrigin) - offset;
        if (std::fabs(denominator) <= kDirectionTolerance) {
            if (distance > kShapeInsideTolerance) {
                return false;
            }
            continue;
        }
        const Real t = -distance / denominator;
        if (denominator < 0.0F) {
            if (t > enter) {
                enter = t;
                enterNormal = normal;
                hasEnterNormal = true;
            }
        } else if (t < exit) {
            exit = t;
        }
        if (enter > exit) {
            return false;
        }
    }
    if (!hasEnterNormal || enter < 0.0F || enter > maxDistance || enter > exit) {
        return false;
    }
    Vec3 worldNormal = TransformDirectionNormalized(body.transform, enterNormal);
    if (worldNormal.LengthSquared() <= 0.0F) {
        worldNormal = -direction;
    }
    hit.body = body.id;
    hit.point = body.transform.TransformPoint(localOrigin + localDirection * enter);
    hit.normal = worldNormal;
    hit.distance = enter;
    return true;
}

} // namespace

namespace {

[[nodiscard]] bool RayBody(const Body3& body, const Vec3& origin, const Vec3& direction,
                           Real maxDistance, RayCastHit3& hit) noexcept {
    switch (body.shape.type) {
    case Shape3Type::Sphere:
        return RaySphere(body, origin, direction, maxDistance, hit);
    case Shape3Type::Capsule:
        return RayCapsule(body, origin, direction, maxDistance, hit);
    case Shape3Type::Box:
        return RayBox(body, origin, direction, maxDistance, hit);
    case Shape3Type::ConvexHull:
        return RayHull(body, origin, direction, maxDistance, hit);
    }
    return false;
}

} // namespace

bool World3::RayCast(const Vec3& origin, const Vec3& direction, Real maxDistance,
                     RayCastHit3& outHit) const noexcept {
    if (!IsFiniteVec3(origin) || !IsFiniteVec3(direction) || !IsFiniteReal(maxDistance) ||
        maxDistance < 0.0F || direction.LengthSquared() <= 0.0F) {
        return false;
    }
    const Vec3 rayDirection = direction.NormalizedOrZero();
    bool found = false;
    RayCastHit3 best{};
    for (const Body3& body : impl_->bodies) {
        if (!body.active) {
            continue;
        }
        RayCastHit3 candidate{};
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

std::vector<BodyId> World3::QueryAabb(const AABB3& region) const {
    std::vector<BodyId> result;
    if (!IsFiniteVec3(region.min) || !IsFiniteVec3(region.max) || region.min.x > region.max.x ||
        region.min.y > region.max.y || region.min.z > region.max.z) {
        return result;
    }
    for (const Body3& body : impl_->bodies) {
        if (!body.active) {
            continue;
        }
        const AABB3 bounds = ComputeWorldAabb(body.shape, body.transform);
        if (bounds.Overlaps(region)) {
            result.push_back(body.id);
        }
    }
    return result;
}

WorldStats World3::Stats() const noexcept {
    return impl_->stats;
}

std::span<const Body3> World3::Bodies() const noexcept {
    return std::span<const Body3>(impl_->bodies.data(), impl_->bodies.size());
}

std::span<const ContactView3> World3::Contacts() const noexcept {
    return std::span<const ContactView3>(impl_->contacts.data(), impl_->contacts.size());
}

std::span<const ContactEvent3> World3::ContactEvents() const noexcept {
    return std::span<const ContactEvent3>(impl_->events.data(), impl_->events.size());
}

void World3::DrawDebug(const DebugDraw3& draw, const DebugDrawOptions3& options) const noexcept {
    const auto line = [&draw](const Vec3& from, const Vec3& to, DebugColor color) noexcept {
        if (draw.line != nullptr) {
            draw.line(draw.userData, from, to, color);
        }
    };
    const auto point = [&draw](const Vec3& position, Real size, DebugColor color) noexcept {
        if (draw.point != nullptr) {
            draw.point(draw.userData, position, size, color);
        }
    };
    const Real markerSize = options.markerSize > 0.0F ? options.markerSize : 0.0F;
    const std::uint32_t segments =
        options.sphereSegments < 3U
            ? 3U
            : (options.sphereSegments > 256U ? 256U : options.sphereSegments);
    constexpr int kBoxEdges[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                      {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    const auto drawBoxLines = [&line, &kBoxEdges](const std::array<Vec3, 8>& corners,
                                                  DebugColor color) {
        for (const auto& edge : kBoxEdges) {
            line(corners[static_cast<std::size_t>(edge[0])],
                 corners[static_cast<std::size_t>(edge[1])], color);
        }
    };

    if (options.shapes) {
        for (const Body3& body : impl_->bodies) {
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
            const Transform3& transform = body.transform;
            switch (body.shape.type) {
            case Shape3Type::Sphere: {
                const Real radius = body.shape.sphere.radius;
                for (int plane = 0; plane < 3; ++plane) {
                    const auto localAt = [plane, radius](Real angle) noexcept {
                        const Real c = std::cos(angle) * radius;
                        const Real s = std::sin(angle) * radius;
                        if (plane == 0) {
                            return Vec3{c, s, 0.0F};
                        }
                        if (plane == 1) {
                            return Vec3{c, 0.0F, s};
                        }
                        return Vec3{0.0F, c, s};
                    };
                    Vec3 previous = transform.TransformPoint(localAt(0.0F));
                    for (std::uint32_t i = 1U; i <= segments; ++i) {
                        const Real angle = kTwoPi * static_cast<Real>(i == segments ? 0U : i) /
                                           static_cast<Real>(segments);
                        const Vec3 current = transform.TransformPoint(localAt(angle));
                        line(previous, current, color);
                        previous = current;
                    }
                }
                break;
            }
            case Shape3Type::Box: {
                const Vec3 halfExtents = body.shape.box.halfExtents;
                std::array<Vec3, 8> corners{};
                for (int index = 0; index < 8; ++index) {
                    const Vec3 local{(index & 1) != 0 ? halfExtents.x : -halfExtents.x,
                                     (index & 2) != 0 ? halfExtents.y : -halfExtents.y,
                                     (index & 4) != 0 ? halfExtents.z : -halfExtents.z};
                    corners[static_cast<std::size_t>(index)] = transform.TransformPoint(local);
                }
                drawBoxLines(corners, color);
                break;
            }
            case Shape3Type::Capsule: {
                const Real radius = body.shape.capsule.radius;
                const Real halfHeight = body.shape.capsule.halfHeight;
                for (int cap = 0; cap < 2; ++cap) {
                    const Real y = cap == 0 ? -halfHeight : halfHeight;
                    Vec3 previous = transform.TransformPoint(Vec3{radius, y, 0.0F});
                    for (std::uint32_t i = 1U; i <= segments; ++i) {
                        const Real angle = kTwoPi * static_cast<Real>(i == segments ? 0U : i) /
                                           static_cast<Real>(segments);
                        const Vec3 current = transform.TransformPoint(
                            Vec3{std::cos(angle) * radius, y, std::sin(angle) * radius});
                        line(previous, current, color);
                        previous = current;
                    }
                }
                for (int spoke = 0; spoke < 4; ++spoke) {
                    const Real angle = static_cast<Real>(spoke) * kHalfPi;
                    const Real x = std::cos(angle) * radius;
                    const Real z = std::sin(angle) * radius;
                    line(transform.TransformPoint(Vec3{x, -halfHeight, z}),
                         transform.TransformPoint(Vec3{x, halfHeight, z}), color);
                }
                const std::uint32_t arcSegments = std::max(3U, segments / 2U);
                for (int cap = 0; cap < 2; ++cap) {
                    const Real centerY = cap == 0 ? halfHeight : -halfHeight;
                    const Real start = cap == 0 ? 0.0F : kPi;
                    const Real end = cap == 0 ? kPi : kTwoPi;
                    for (int plane = 0; plane < 2; ++plane) {
                        const auto localAt = [plane, centerY, radius](Real angle) noexcept {
                            const Real s = std::sin(angle) * radius;
                            const Real c = std::cos(angle) * radius;
                            return plane == 0 ? Vec3{c, centerY + s, 0.0F}
                                              : Vec3{0.0F, centerY + s, c};
                        };
                        Vec3 previous = transform.TransformPoint(localAt(start));
                        for (std::uint32_t i = 1U; i <= arcSegments; ++i) {
                            const Real angle = start + (end - start) * static_cast<Real>(i) /
                                                           static_cast<Real>(arcSegments);
                            const Vec3 current = transform.TransformPoint(localAt(angle));
                            line(previous, current, color);
                            previous = current;
                        }
                    }
                }
                break;
            }
            case Shape3Type::ConvexHull: {
                const ConvexHull& hull = body.shape.hull;
                for (std::size_t i = 0U; i < hull.faceCount; ++i) {
                    const HullFace3& face = hull.faces[i];
                    const Vec3 a = transform.TransformPoint(hull.vertices[face.a]);
                    const Vec3 b = transform.TransformPoint(hull.vertices[face.b]);
                    const Vec3 c = transform.TransformPoint(hull.vertices[face.c]);
                    line(a, b, color);
                    line(b, c, color);
                    line(c, a, color);
                }
                break;
            }
            }
        }
    }

    if (options.aabbs) {
        for (const Body3& body : impl_->bodies) {
            if (!body.active) {
                continue;
            }
            const AABB3 aabb = ComputeWorldAabb(body.shape, body.transform);
            std::array<Vec3, 8> corners{};
            for (int index = 0; index < 8; ++index) {
                corners[static_cast<std::size_t>(index)] =
                    Vec3{(index & 1) != 0 ? aabb.max.x : aabb.min.x,
                         (index & 2) != 0 ? aabb.max.y : aabb.min.y,
                         (index & 4) != 0 ? aabb.max.z : aabb.min.z};
            }
            drawBoxLines(corners, kDebugColorAabb);
        }
    }

    if (options.velocities || options.centerOfMass) {
        for (const Body3& body : impl_->bodies) {
            if (!body.active) {
                continue;
            }
            const Vec3 center = WorldCenterOfMass(body);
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
        impl_->RefreshJointViews();
        for (const Joint3View& joint : impl_->jointViews) {
            line(joint.worldAnchorA, joint.worldAnchorB, kDebugColorJoint);
            point(joint.worldAnchorA, markerSize, kDebugColorJointAnchor);
            point(joint.worldAnchorB, markerSize, kDebugColorJointAnchor);
        }
    }

    if (options.contacts) {
        for (const ContactView3& contact : impl_->contacts) {
            const ContactManifold3& manifold = contact.manifold;
            for (std::uint8_t i = 0U; i < manifold.pointCount && i < kMaxManifoldPoints3; ++i) {
                const ContactPoint3& contactPoint = manifold.points[i];
                point(contactPoint.position, markerSize, kDebugColorContactPoint);
                if (options.contactNormals) {
                    const Vec3 end =
                        contactPoint.position + manifold.normal * options.contactNormalLength;
                    line(contactPoint.position, end, kDebugColorContactNormal);
                }
            }
        }
    }
}

} // namespace vectors
