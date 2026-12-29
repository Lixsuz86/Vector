#pragma once

#include "vectors/math/real.hpp"

#include <cmath>

namespace vectors {

/// 2D vector in the XY plane, with +Y up and positive angles counter-clockwise.
///
/// Value type: trivially copyable, no heap allocation, all arithmetic is Real.
struct Vec2 {
    Real x = 0.0F;
    Real y = 0.0F;

    constexpr Vec2() noexcept = default;

    constexpr Vec2(Real xValue, Real yValue) noexcept : x(xValue), y(yValue) {}

    [[nodiscard]] constexpr Real LengthSquared() const noexcept {
        return x * x + y * y;
    }

    [[nodiscard]] Real Length() const noexcept {
        return std::sqrt(LengthSquared());
    }

    /// Returns a unit vector in the same direction, or the zero vector when
    /// this vector has zero length so degenerate input never produces NaN.
    [[nodiscard]] Vec2 NormalizedOrZero() const noexcept {
        const Real lengthSquared = LengthSquared();
        if (lengthSquared <= 0.0F) {
            return Vec2{};
        }
        const Real inverseLength = 1.0F / std::sqrt(lengthSquared);
        return Vec2{x * inverseLength, y * inverseLength};
    }

    constexpr Vec2& operator+=(const Vec2& rhs) noexcept {
        x += rhs.x;
        y += rhs.y;
        return *this;
    }

    constexpr Vec2& operator-=(const Vec2& rhs) noexcept {
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }

    constexpr Vec2& operator*=(Real scalar) noexcept {
        x *= scalar;
        y *= scalar;
        return *this;
    }

    constexpr Vec2& operator/=(Real scalar) noexcept {
        x /= scalar;
        y /= scalar;
        return *this;
    }

    [[nodiscard]] constexpr Vec2 operator-() const noexcept {
        return Vec2{-x, -y};
    }
};

[[nodiscard]] constexpr Vec2 operator+(const Vec2& lhs, const Vec2& rhs) noexcept {
    return Vec2{lhs.x + rhs.x, lhs.y + rhs.y};
}

[[nodiscard]] constexpr Vec2 operator-(const Vec2& lhs, const Vec2& rhs) noexcept {
    return Vec2{lhs.x - rhs.x, lhs.y - rhs.y};
}

[[nodiscard]] constexpr Vec2 operator*(const Vec2& vector, Real scalar) noexcept {
    return Vec2{vector.x * scalar, vector.y * scalar};
}

[[nodiscard]] constexpr Vec2 operator*(Real scalar, const Vec2& vector) noexcept {
    return Vec2{vector.x * scalar, vector.y * scalar};
}

[[nodiscard]] constexpr Vec2 operator/(const Vec2& vector, Real scalar) noexcept {
    return Vec2{vector.x / scalar, vector.y / scalar};
}

/// Dot product: a.x * b.x + a.y * b.y.
[[nodiscard]] constexpr Real Dot(const Vec2& a, const Vec2& b) noexcept {
    return a.x * b.x + a.y * b.y;
}

/// 2D cross product (z component of the 3D cross product): a.x * b.y - a.y * b.x.
[[nodiscard]] constexpr Real Cross(const Vec2& a, const Vec2& b) noexcept {
    return a.x * b.y - a.y * b.x;
}

/// Scalar (angular velocity) crossed with a vector (lever arm): scalar x vector.
[[nodiscard]] constexpr Vec2 Cross(Real scalar, const Vec2& vector) noexcept {
    return Vec2{-scalar * vector.y, scalar * vector.x};
}

/// Vector (lever arm) crossed with a scalar (torque component): vector x scalar.
[[nodiscard]] constexpr Vec2 Cross(const Vec2& vector, Real scalar) noexcept {
    return Vec2{vector.y * scalar, -vector.x * scalar};
}

} // namespace vectors
