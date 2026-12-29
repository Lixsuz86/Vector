#pragma once

#include "vectors/world/debug_draw_common.hpp"

#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

namespace vectors {

/// Selection and scales for World::DrawDebug. Lengths are in meters and
/// velocityScale converts m/s into a drawn line length in meters per second.
struct DebugDrawOptions {
    bool shapes = true;
    bool aabbs = false;
    bool contacts = true;
    bool contactNormals = true;
    bool velocities = false;
    bool joints = true;
    bool centerOfMass = false;
    /// Encodes awake/sleep/static/kinematic state through shape colors.
    bool sleepState = true;
    std::uint32_t circleSegments = 24U;
    Real contactNormalLength = 0.35F;
    Real velocityScale = 0.1F;
    Real markerSize = 0.08F;
};

/// Render-independent debug geometry sink. Callbacks receive values only; the
/// core never invokes rendering or platform code. Callbacks must not throw.
struct DebugDraw {
    void* userData = nullptr;
    void (*line)(void* userData, const Vec2& from, const Vec2& to, DebugColor color) = nullptr;
    void (*point)(void* userData, const Vec2& position, Real size, DebugColor color) = nullptr;
};

} // namespace vectors
