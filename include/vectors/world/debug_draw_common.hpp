#pragma once

#include <cstdint>

namespace vectors {

/// Packed 0xRRGGBBAA debug color used by the render-independent DrawDebug APIs.
using DebugColor = std::uint32_t;

/// Default palette for World::DrawDebug and World3::DrawDebug output.
inline constexpr DebugColor kDebugColorShapeDynamic = 0x4CC9F0FFU;
inline constexpr DebugColor kDebugColorShapeSleeping = 0x6C7A89FFU;
inline constexpr DebugColor kDebugColorShapeStatic = 0x8A96A3FFU;
inline constexpr DebugColor kDebugColorShapeKinematic = 0xB37CE5FFU;
inline constexpr DebugColor kDebugColorAabb = 0x8A96A340U;
inline constexpr DebugColor kDebugColorContactPoint = 0xFFF26BFFU;
inline constexpr DebugColor kDebugColorContactNormal = 0xFF5A40FFU;
inline constexpr DebugColor kDebugColorJoint = 0xFAC74DFFU;
inline constexpr DebugColor kDebugColorJointAnchor = 0xFAEB9AFFU;
inline constexpr DebugColor kDebugColorVelocity = 0x5CF27AFFU;
inline constexpr DebugColor kDebugColorCenterOfMass = 0xFFFFFFFFU;

} // namespace vectors
