#pragma once

#include "vectors/math/real.hpp"

#include <cmath>

namespace vectors {

/// 3D vector in a right-handed coordinate system with +Y up.
///
/// Value type: trivially copyable, no heap allocation, all arithmetic is Real.
struct Vec3 {
    Real x = 0.0F;
    Real y = 0.0F;
    Real z = 0.0F;

    constexpr Vec3() noexcept = default;

    constexpr Vec3(Real xValue, Real yValue, Real zValue) noexcept
        : x(xValue), y(yValue), z(zValue) {}

    [[nodiscard]] constexpr Real LengthSquared() const noexcept {
        return x * x + y * y + z * z;
    }

    [[nodiscard]] Real Length() const noexcept {
        return std::sqrt(LengthSquared());
    }

    /// Returns a unit vector in the same direction, or the zero vector when
    /// this vector has zero length so degenerate input never produces NaN.
    [[nodiscard]] Vec3 NormalizedOrZero() const noexcept {
        const Real lengthSquared = LengthSquared();
        if (lengthSquared <= 0.0F) {
            return Vec3{};
        }
        const Real inverseLength = 1.0F / std::sqrt(lengthSquared);
        return Vec3{x * inverseLength, y * inverseLength, z * inverseLength};
    }

    constexpr Vec3& operator+=(const Vec3& rhs) noexcept {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    constexpr Vec3& operator-=(const Vec3& rhs) noexcept {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }

    constexpr Vec3& operator*=(Real scalar) noexcept {
        x *= scalar;
        y *= scalar;
        z *= scalar;
        return *this;
    }

    constexpr Vec3& operator/=(Real scalar) noexcept {
        x /= scalar;
        y /= scalar;
        z /= scalar;
        return *this;
    }
};

[[nodiscard]] constexpr Vec3 operator+(const Vec3& lhs, const Vec3& rhs) noexcept {
    return Vec3{lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z};
}

[[nodiscard]] constexpr Vec3 operator-(const Vec3& lhs, const Vec3& rhs) noexcept {
    return Vec3{lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z};
}

[[nodiscard]] constexpr Vec3 operator-(const Vec3& vector) noexcept {
    return Vec3{-vector.x, -vector.y, -vector.z};
}

[[nodiscard]] constexpr Vec3 operator*(const Vec3& vector, Real scalar) noexcept {
    return Vec3{vector.x * scalar, vector.y * scalar, vector.z * scalar};
}

[[nodiscard]] constexpr Vec3 operator*(Real scalar, const Vec3& vector) noexcept {
    return Vec3{vector.x * scalar, vector.y * scalar, vector.z * scalar};
}

[[nodiscard]] constexpr Vec3 operator/(const Vec3& vector, Real scalar) noexcept {
    return Vec3{vector.x / scalar, vector.y / scalar, vector.z / scalar};
}

/// Dot product: a.x * b.x + a.y * b.y + a.z * b.z.
[[nodiscard]] constexpr Real Dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// Right-handed cross product: a x b.
[[nodiscard]] constexpr Vec3 Cross(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

[[nodiscard]] constexpr Vec3 ComponentMultiply(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x * b.x, a.y * b.y, a.z * b.z};
}

[[nodiscard]] constexpr Vec3 ComponentAbs(const Vec3& value) noexcept {
    return Vec3{value.x >= 0.0F ? value.x : -value.x, value.y >= 0.0F ? value.y : -value.y,
                value.z >= 0.0F ? value.z : -value.z};
}

[[nodiscard]] constexpr Vec3 ComponentMax(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}

[[nodiscard]] constexpr Vec3 ComponentMin(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}

} // namespace vectors
