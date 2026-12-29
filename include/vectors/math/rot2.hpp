#pragma once

#include "vectors/math/real.hpp"
#include "vectors/math/vec2.hpp"

#include <cmath>

namespace vectors {

/// 2D rotation stored as a unit complex pair (cos, sin).
///
/// Storing the cosine/sine pair keeps point rotation and composition free of
/// trigonometric calls in simulation loops. Positive angles rotate counter-clockwise.
class Rot2 {
public:
    /// Identity rotation.
    constexpr Rot2() noexcept = default;

    /// Builds a rotation from an angle in radians, wrapped to [-pi, pi).
    [[nodiscard]] static Rot2 FromAngle(Real radians) noexcept {
        const Real wrapped = WrapAngle(radians);
        return Rot2{std::cos(wrapped), std::sin(wrapped)};
    }

    /// Rebuilds a rotation from an existing unit cosine/sine pair without
    /// trigonometric round-tripping. Intended for serialization loaders; the
    /// caller must supply a finite unit pair so the stored rotation stays valid.
    [[nodiscard]] static constexpr Rot2 FromCosSin(Real cosine, Real sine) noexcept {
        return Rot2{cosine, sine};
    }

    [[nodiscard]] constexpr Real Cos() const noexcept {
        return cosine_;
    }

    [[nodiscard]] constexpr Real Sin() const noexcept {
        return sine_;
    }

    /// Returns the equivalent angle in [-pi, pi), computed with atan2.
    /// Because the cosine/sine pair is the stored state, boundary angles such as
    /// pi may come back just inside the interval rather than at the exact endpoint.
    [[nodiscard]] Real Angle() const noexcept {
        Real angle = std::atan2(sine_, cosine_);
        if (angle >= kPi) {
            angle -= kTwoPi;
        }
        return angle;
    }

    /// Inverse rotation for a unit rotation (complex conjugate).
    [[nodiscard]] constexpr Rot2 Inverse() const noexcept {
        return Rot2{cosine_, -sine_};
    }

    /// Rotates a vector by this rotation.
    [[nodiscard]] constexpr Vec2 Rotate(const Vec2& vector) const noexcept {
        return Vec2{cosine_ * vector.x - sine_ * vector.y, sine_ * vector.x + cosine_ * vector.y};
    }

    /// Composes two rotations: (a * b) applies b first, then a.
    [[nodiscard]] constexpr Rot2 operator*(const Rot2& rhs) const noexcept {
        return Rot2{cosine_ * rhs.cosine_ - sine_ * rhs.sine_,
                    sine_ * rhs.cosine_ + cosine_ * rhs.sine_};
    }

    [[nodiscard]] constexpr Vec2 operator*(const Vec2& vector) const noexcept {
        return Rotate(vector);
    }

private:
    constexpr Rot2(Real cosine, Real sine) noexcept : cosine_(cosine), sine_(sine) {}

    Real cosine_ = 1.0F;
    Real sine_ = 0.0F;
};

} // namespace vectors
