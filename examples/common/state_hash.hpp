#pragma once

#include "vectors/dynamics/body.hpp"
#include "vectors/world/world.hpp"
#include "vectors/world/world3.hpp"

#include <bit>
#include <cstdint>

namespace vectors::examples {

/// Deterministic 64-bit FNV-1a hash of the observable world state: gravity,
/// stats, active bodies, joints, contacts and contact events. Used by
/// determinism replay checks; never depends on pointer values or padding.
inline std::uint64_t WorldStateHash(const World& world) {
    std::uint64_t hash = 14695981039346656037ULL;
    const auto hashU64 = [&hash](std::uint64_t value) noexcept {
        for (unsigned int shift = 0U; shift < 64U; shift += 8U) {
            hash ^= (value >> shift) & 0xFFULL;
            hash *= 1099511628211ULL;
        }
    };
    const auto hashU32 = [&hashU64](std::uint32_t value) noexcept {
        hashU64(static_cast<std::uint64_t>(value));
    };
    const auto hashReal = [&hashU32](Real value) noexcept {
        hashU32(std::bit_cast<std::uint32_t>(value));
    };
    const auto hashVec = [&hashReal](const Vec2& value) noexcept {
        hashReal(value.x);
        hashReal(value.y);
    };

    hashVec(world.Gravity());

    const WorldStats stats = world.Stats();
    hashU32(stats.bodyCount);
    hashU32(stats.awakeBodies);
    hashU32(stats.sleepingBodies);
    hashU32(stats.broadphasePairs);
    hashU32(stats.narrowphasePairs);
    hashU32(stats.contactConstraints);
    hashU32(stats.solvedContactConstraints);
    hashU32(stats.solverIterations);

    for (const Body& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        hashU64(body.id.Value());
        hashU32(static_cast<std::uint32_t>(body.type));
        hashU32(static_cast<std::uint32_t>(body.motionQuality));
        hashU32(static_cast<std::uint32_t>(body.isSensor ? 1U : 0U));
        hashU32(static_cast<std::uint32_t>(body.awake ? 1U : 0U));
        hashVec(body.transform.Translation());
        hashReal(body.transform.Rotation().Cos());
        hashReal(body.transform.Rotation().Sin());
        hashVec(body.linearVelocity);
        hashReal(body.angularVelocity);
        hashReal(body.mass);
        hashReal(body.momentOfInertia);
        hashVec(body.centerOfMass);
        hashU32(static_cast<std::uint32_t>(body.filter.categoryBits));
        hashU32(static_cast<std::uint32_t>(body.filter.maskBits));
        hashU32(static_cast<std::uint32_t>(body.filter.groupIndex));
    }

    for (const JointView& joint : world.Joints()) {
        hashU64(joint.id.Value());
        hashU32(static_cast<std::uint32_t>(joint.type));
        hashU64(joint.bodyA.Value());
        hashU64(joint.bodyB.Value());
        hashU32(static_cast<std::uint32_t>(joint.collideConnected ? 1U : 0U));
        hashVec(joint.worldAnchorA);
        hashVec(joint.worldAnchorB);
    }

    for (const ContactView& contact : world.Contacts()) {
        hashU64(contact.bodyA.Value());
        hashU64(contact.bodyB.Value());
        hashVec(contact.manifold.normal);
        hashU32(contact.manifold.pointCount);
        for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
            const ContactPoint& point = contact.manifold.points[i];
            hashVec(point.position);
            hashReal(point.penetration);
            hashU32(point.featureId);
        }
    }

    for (const ContactEvent& event : world.ContactEvents()) {
        hashU32(static_cast<std::uint32_t>(event.type));
        hashU64(event.bodyA.Value());
        hashU64(event.bodyB.Value());
        hashU32(static_cast<std::uint32_t>(event.isSensor ? 1U : 0U));
    }
    return hash;
}

/// Deterministic 64-bit FNV-1a hash of observable World3 state: gravity, stats,
/// active bodies, joint views, contacts and contact events. Never depends on
/// pointer values or padding.
inline std::uint64_t WorldStateHash(const World3& world) {
    std::uint64_t hash = 14695981039346656037ULL;
    const auto hashU64 = [&hash](std::uint64_t value) noexcept {
        for (unsigned int shift = 0U; shift < 64U; shift += 8U) {
            hash ^= (value >> shift) & 0xFFULL;
            hash *= 1099511628211ULL;
        }
    };
    const auto hashU32 = [&hashU64](std::uint32_t value) noexcept {
        hashU64(static_cast<std::uint64_t>(value));
    };
    const auto hashReal = [&hashU32](Real value) noexcept {
        hashU32(std::bit_cast<std::uint32_t>(value));
    };
    const auto hashVec3 = [&hashReal](const Vec3& value) noexcept {
        hashReal(value.x);
        hashReal(value.y);
        hashReal(value.z);
    };
    const auto hashQuat = [&hashReal](const Quat& value) noexcept {
        hashReal(value.w);
        hashReal(value.x);
        hashReal(value.y);
        hashReal(value.z);
    };

    hashVec3(world.Gravity());
    const WorldStats stats = world.Stats();
    hashU32(stats.bodyCount);
    hashU32(stats.awakeBodies);
    hashU32(stats.sleepingBodies);
    hashU32(stats.broadphasePairs);
    hashU32(stats.narrowphasePairs);
    hashU32(stats.contactConstraints);
    hashU32(stats.solvedContactConstraints);
    hashU32(stats.solverIterations);

    for (const Body3& body : world.Bodies()) {
        if (!body.active) {
            continue;
        }
        hashU64(body.id.Value());
        hashU32(static_cast<std::uint32_t>(body.type));
        hashU32(static_cast<std::uint32_t>(body.motionQuality));
        hashU32(static_cast<std::uint32_t>(body.isSensor ? 1U : 0U));
        hashU32(static_cast<std::uint32_t>(body.awake ? 1U : 0U));
        hashVec3(body.transform.Translation());
        hashQuat(body.transform.Rotation());
        hashVec3(body.linearVelocity);
        hashVec3(body.angularVelocity);
        hashReal(body.mass);
        hashReal(body.inverseMass);
        hashVec3(body.centerOfMass);
        hashU32(static_cast<std::uint32_t>(body.filter.categoryBits));
        hashU32(static_cast<std::uint32_t>(body.filter.maskBits));
        hashU32(static_cast<std::uint32_t>(body.filter.groupIndex));
    }

    for (const Joint3View& joint : world.Joints()) {
        hashU64(joint.id.Value());
        hashU32(static_cast<std::uint32_t>(joint.type));
        hashU64(joint.bodyA.Value());
        hashU64(joint.bodyB.Value());
        hashU32(static_cast<std::uint32_t>(joint.collideConnected ? 1U : 0U));
        hashVec3(joint.worldAnchorA);
        hashVec3(joint.worldAnchorB);
    }

    for (const ContactView3& contact : world.Contacts()) {
        hashU64(contact.bodyA.Value());
        hashU64(contact.bodyB.Value());
        hashVec3(contact.manifold.normal);
        hashU32(contact.manifold.pointCount);
        for (std::uint8_t i = 0U; i < contact.manifold.pointCount; ++i) {
            const ContactPoint3& point = contact.manifold.points[i];
            hashVec3(point.position);
            hashReal(point.penetration);
            hashU32(point.featureId);
        }
    }

    for (const ContactEvent3& event : world.ContactEvents()) {
        hashU32(static_cast<std::uint32_t>(event.type));
        hashU64(event.bodyA.Value());
        hashU64(event.bodyB.Value());
        hashU32(static_cast<std::uint32_t>(event.isSensor ? 1U : 0U));
    }
    return hash;
}

} // namespace vectors::examples
