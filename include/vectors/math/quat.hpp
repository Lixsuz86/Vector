#pragma once

#include "vectors/math/mat3.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/vec3.hpp"

#include <cmath>

namespace vectors {

/// Unit quaternion for 3D rotations using the right-hand rule.
///
/// Composition is Hamilton product order: (a * b) applies b first, then a.
/// Positive rotation about an axis follows the right-hand rule; a vector is
/// rotated as q * v * q^-1.
struct Quat {
    Real w = 1.0F;
    Real x = 0.0F;
    Real y = 0.0F;
    Real z = 0.0F;

    constexpr Quat() noexcept = default;

    constexpr Quat(Real wValue, Real xValue, Real yValue, Real zValue) noexcept
        : w(wValue), x(xValue), y(yValue), z(zValue) {}

    /// Builds a rotation from an axis and angle in radians. Zero-length or
    /// non-finite axes yield the identity rotation.
    [[nodiscard]] static Quat FromAxisAngle(const Vec3& axis, Real radians) noexcept {
        if (!std::isfinite(radians) || !std::isfinite(axis.x) || !std::isfinite(axis.y) ||
            !std::isfinite(axis.z)) {
            return Quat{};
        }
        const Vec3 unitAxis = axis.NormalizedOrZero();
        if (unitAxis.LengthSquared() <= 0.0F) {
            return Quat{};
        }
        const Real halfAngle = 0.5F * radians;
        const Real halfSine = std::sin(halfAngle);
        return Quat{std::cos(halfAngle), unitAxis.x * halfSine, unitAxis.y * halfSine,
                    unitAxis.z * halfSine};
    }

    /// Converts an orthonormal rotation matrix to a quaternion.
    [[nodiscard]] static Quat FromRotationMatrix(const Mat3& matrix) noexcept {
        const Vec3& c0 = matrix.columns[0];
        const Vec3& c1 = matrix.columns[1];
        const Vec3& c2 = matrix.columns[2];
        const Real trace = c0.x + c1.y + c2.z;
        Quat result{};
        if (trace > 0.0F) {
            const Real scale = 2.0F * std::sqrt(trace + 1.0F);
            result.w = 0.25F * scale;
            result.x = (c1.z - c2.y) / scale;
            result.y = (c2.x - c0.z) / scale;
            result.z = (c0.y - c1.x) / scale;
        } else if (c0.x > c1.y && c0.x > c2.z) {
            const Real scale = 2.0F * std::sqrt(1.0F + c0.x - c1.y - c2.z);
            result.w = (c1.z - c2.y) / scale;
            result.x = 0.25F * scale;
            result.y = (c1.x + c0.y) / scale;
            result.z = (c2.x + c0.z) / scale;
        } else if (c1.y > c2.z) {
            const Real scale = 2.0F * std::sqrt(1.0F + c1.y - c0.x - c2.z);
            result.w = (c2.x - c0.z) / scale;
            result.x = (c1.x + c0.y) / scale;
            result.y = 0.25F * scale;
            result.z = (c2.y + c1.z) / scale;
        } else {
            const Real scale = 2.0F * std::sqrt(1.0F + c2.z - c0.x - c1.y);
            result.w = (c0.y - c1.x) / scale;
            result.x = (c2.x + c0.z) / scale;
            result.y = (c2.y + c1.z) / scale;
            result.z = 0.25F * scale;
        }
        return result.Normalized();
    }

    [[nodiscard]] constexpr Real LengthSquared() const noexcept {
        return w * w + x * x + y * y + z * z;
    }

    /// Returns a unit quaternion; zero or non-finite input returns identity.
    [[nodiscard]] Quat Normalized() const noexcept {
        const Real lengthSquared = LengthSquared();
        if (!std::isfinite(lengthSquared) || lengthSquared <= 0.0F) {
            return Quat{};
        }
        const Real inverseLength = 1.0F / std::sqrt(lengthSquared);
        return Quat{w * inverseLength, x * inverseLength, y * inverseLength, z * inverseLength};
    }

    [[nodiscard]] constexpr Quat Conjugate() const noexcept {
        return Quat{w, -x, -y, -z};
    }

    [[nodiscard]] constexpr Quat Inverse() const noexcept {
        return Conjugate();
    }

    [[nodiscard]] constexpr Quat operator*(const Quat& rhs) const noexcept {
        return Quat{w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
                    w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
                    w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
                    w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w};
    }

    /// Rotates a vector by this unit quaternion.
    [[nodiscard]] constexpr Vec3 Rotate(const Vec3& vector) const noexcept {
        const Vec3 imaginary{x, y, z};
        const Vec3 twiceCross = Cross(imaginary, vector) * 2.0F;
        return vector + twiceCross * w + Cross(imaginary, twiceCross);
    }

    [[nodiscard]] constexpr Vec3 operator*(const Vec3& vector) const noexcept {
        return Rotate(vector);
    }

    /// Builds the equivalent rotation matrix (columns are rotated basis vectors).
    [[nodiscard]] constexpr Mat3 ToMat3() const noexcept {
        return Mat3{Rotate(Vec3{1.0F, 0.0F, 0.0F}), Rotate(Vec3{0.0F, 1.0F, 0.0F}),
                    Rotate(Vec3{0.0F, 0.0F, 1.0F})};
    }
};

} // namespace vectors
