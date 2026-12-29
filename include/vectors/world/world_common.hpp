#pragma once

#include "vectors/math/real.hpp"

#include <cstdint>

namespace vectors {

/// Named contact solver constants shared by the 2D and 3D cores.
///
/// The sequential-impulse formulation is documented in ADR-003 (2D) and is
/// reused unchanged in 3D with a two-tangent friction pyramid (ADR-007).
inline constexpr int kVelocityIterations = 20;
/// 3D velocity iterations. Box-box manifolds have up to four contact points
/// with two friction tangents each, so 3D stacks need more sequential-impulse
/// sweeps to converge to sleep within the Phase 8 stability and perf budgets
/// (documented in ADR-007).
inline constexpr int kVelocityIterations3D = 40;
inline constexpr int kPositionIterations = 8;
inline constexpr Real kRestitutionVelocityThreshold = 1.0F;
inline constexpr Real kLinearSlop = 0.002F;
inline constexpr Real kBaumgarte = 0.2F;
inline constexpr Real kMaxCorrectionVelocity = 3.0F;

/// Named joint solver constants.
/// Velocity-level Baumgarte stabilization corrects joint drift without a
/// separate joint position pass; correction speeds are capped for stability.
inline constexpr Real kJointBaumgarte = 0.2F;
inline constexpr Real kJointLinearCorrectionLimit = 10.0F;
inline constexpr Real kJointAngularCorrectionLimit = 10.0F;

/// Sleep thresholds for dynamic bodies.
/// A body is sleep-eligible while its speed is at most kLinearSleepTolerance,
/// its angular speed at most kAngularSleepTolerance, and an island sleeps only
/// after all of its dynamic members stayed eligible for kTimeToSleep seconds.
inline constexpr Real kLinearSleepTolerance = 0.02F;
inline constexpr Real kAngularSleepTolerance = 0.05F;
inline constexpr Real kTimeToSleep = 0.5F;

/// Per-step simulation counters. Collecting stats never allocates.
///
/// - bodyCount: active bodies (static, dynamic, kinematic).
/// - awakeBodies: active dynamic bodies that are awake plus all kinematic bodies.
/// - sleepingBodies: active dynamic bodies that are asleep.
/// - broadphasePairs: overlapping AABB pairs returned by the broadphase.
/// - narrowphasePairs: pairs evaluated by narrowphase after static-static,
///   filter and collideConnected joint exclusion.
/// - contactConstraints: total non-sensor contact points (up to 2 per touching
///   pair in 2D, up to 4 in 3D).
/// - solvedContactConstraints: contact points processed by the active-island
///   solver (0 when every dynamic body sleeps or no contacts exist).
/// - solverIterations: velocity iterations executed when at least one active
///   island had a contact or joint constraint (0 when none ran).
struct WorldStats {
    std::uint32_t bodyCount = 0U;
    std::uint32_t awakeBodies = 0U;
    std::uint32_t sleepingBodies = 0U;
    std::uint32_t broadphasePairs = 0U;
    std::uint32_t narrowphasePairs = 0U;
    std::uint32_t contactConstraints = 0U;
    std::uint32_t solvedContactConstraints = 0U;
    std::uint32_t solverIterations = 0U;
};

enum class ContactEventType : std::uint8_t {
    Begin,
    End,
};

} // namespace vectors
