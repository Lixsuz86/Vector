#pragma once

#include <cmath>

namespace vectors {

/// Single scalar type used by the physics core.
///
/// All simulation math is single precision so behaviour stays deterministic,
/// memory traffic stays predictable, and the 2D core can later share scalar
/// conventions with the 3D core. Test oracles may use double precision.
using Real = float;

/// Pi in Real precision.
inline constexpr Real kPi = 3.14159265358979323846F;

/// Two pi in Real precision.
inline constexpr Real kTwoPi = 6.28318530717958647692F;

/// Half pi in Real precision.
inline constexpr Real kHalfPi = 1.57079632679489661923F;

/// Absolute tolerance for unit-scale math checks (dimensionless or unit-scale values).
/// At magnitude 1, the float ULP is about 1.2e-7; 1e-5 absorbs accumulated roundoff
/// from short vector/rotation/transform round trips without hiding real errors.
inline constexpr Real kMathTolerance = 1.0e-5F;

/// Absolute tolerance for angles in radians (roughly 0.00057 degrees).
inline constexpr Real kAngleTolerance = 1.0e-5F;

/// Absolute tolerance for world-space lengths in meters.
/// At 100 m the float ULP is about 7.6e-6 m, so 1e-4 m leaves a small margin.
inline constexpr Real kPositionTolerance = 1.0e-4F;

/// Returns true when |a - b| <= tolerance. The tolerance must be non-negative.
/// NaN inputs compare false.
[[nodiscard]] constexpr bool IsNearlyEqual(Real a, Real b, Real tolerance) noexcept {
    const Real difference = a >= b ? a - b : b - a;
    return difference <= tolerance;
}

/// Returns true when |value| <= tolerance. The tolerance must be non-negative.
[[nodiscard]] constexpr bool IsNearlyZero(Real value, Real tolerance) noexcept {
    return IsNearlyEqual(value, 0.0F, tolerance);
}

/// Wraps an angle in radians into the canonical range [-pi, pi).
///
/// Exact +pi maps to -pi; -pi stays -pi. Non-finite inputs propagate as NaN
/// because std::fmod returns NaN for infinities and NaNs.
[[nodiscard]] inline Real WrapAngle(Real radians) noexcept {
    Real wrapped = std::fmod(radians, kTwoPi);
    if (wrapped >= kPi) {
        wrapped -= kTwoPi;
    } else if (wrapped < -kPi) {
        wrapped += kTwoPi;
    }
    return wrapped;
}

} // namespace vectors
