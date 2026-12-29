#pragma once

#include "vectors/world/debug_draw_common.hpp"

#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"

#include <cstdint>

namespace vectors {

/// Selection and scales for World3::DrawDebug. Lengths are in meters and
/// velocityScale converts m/s into a drawn line length in meters per second.
struct DebugDrawOptions3 {
    bool shapes = true;
    bool aabbs = false;
    bool contacts = true;
    bool contactNormals = true;
    bool velocities = false;
    bool joints = true;
    bool centerOfMass = false;
    /// Encodes awake/sleep/static/kinematic state through shape colors.
    bool sleepState = true;
    std::uint32_t sphereSegments = 20U;
    Real contactNormalLength = 0.35F;
    Real velocityScale = 0.1F;
    Real markerSize = 0.08F;
};

/// Render-independent 3D debug geometry sink. Callbacks receive values only;
/// the core never invokes rendering or platform code. Callbacks must not throw.
struct DebugDraw3 {
    void* userData = nullptr;
    void (*line)(void* userData, const Vec3& from, const Vec3& to, DebugColor color) = nullptr;
    void (*point)(void* userData, const Vec3& position, Real size, DebugColor color) = nullptr;
};

} // namespace vectors
