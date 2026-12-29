#pragma once

#include "vectors/math/vec3.hpp"

#include <array>

namespace vectors {

/// Smallest determinant magnitude accepted as invertible for unit-scale matrices.
inline constexpr Real kMatrixDeterminantTolerance = 1.0e-12F;

/// 3x3 matrix stored as three column vectors.
///
/// Matches the column-vector convention used by Transform3 and inertia tensors:
/// `matrix * vector` is a linear combination of the columns.
struct Mat3 {
    std::array<Vec3, 3> columns{};

    constexpr Mat3() noexcept = default;

    constexpr Mat3(const Vec3& first, const Vec3& second, const Vec3& third) noexcept
        : columns{first, second, third} {}

    [[nodiscard]] static constexpr Mat3 Identity() noexcept {
        return Mat3{Vec3{1.0F, 0.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F}, Vec3{0.0F, 0.0F, 1.0F}};
    }

    [[nodiscard]] static constexpr Mat3 Zero() noexcept {
        return Mat3{};
    }

    /// Returns a diagonal matrix with the supplied entries.
    [[nodiscard]] static constexpr Mat3 Diagonal(const Vec3& diagonal) noexcept {
        return Mat3{Vec3{diagonal.x, 0.0F, 0.0F}, Vec3{0.0F, diagonal.y, 0.0F},
                    Vec3{0.0F, 0.0F, diagonal.z}};
    }

    [[nodiscard]] constexpr Vec3 operator*(const Vec3& vector) const noexcept {
        return columns[0] * vector.x + columns[1] * vector.y + columns[2] * vector.z;
    }

    [[nodiscard]] constexpr Mat3 operator*(const Mat3& rhs) const noexcept {
        return Mat3{*this * rhs.columns[0], *this * rhs.columns[1], *this * rhs.columns[2]};
    }

    [[nodiscard]] constexpr Mat3 operator+(const Mat3& rhs) const noexcept {
        return Mat3{columns[0] + rhs.columns[0], columns[1] + rhs.columns[1],
                    columns[2] + rhs.columns[2]};
    }

    [[nodiscard]] constexpr Mat3 operator-(const Mat3& rhs) const noexcept {
        return Mat3{columns[0] - rhs.columns[0], columns[1] - rhs.columns[1],
                    columns[2] - rhs.columns[2]};
    }

    [[nodiscard]] constexpr Mat3 operator*(Real scalar) const noexcept {
        return Mat3{columns[0] * scalar, columns[1] * scalar, columns[2] * scalar};
    }

    [[nodiscard]] constexpr Mat3 Transposed() const noexcept {
        return Mat3{Vec3{columns[0].x, columns[1].x, columns[2].x},
                    Vec3{columns[0].y, columns[1].y, columns[2].y},
                    Vec3{columns[0].z, columns[1].z, columns[2].z}};
    }

    [[nodiscard]] constexpr Real Trace() const noexcept {
        return columns[0].x + columns[1].y + columns[2].z;
    }

    [[nodiscard]] constexpr Real Determinant() const noexcept {
        return Dot(columns[0], Cross(columns[1], columns[2]));
    }

    /// Computes the inverse. Returns false and leaves out unchanged when singular.
    [[nodiscard]] bool TryInverse(Mat3& out) const noexcept {
        const Real determinant = Determinant();
        if (!std::isfinite(determinant) || std::fabs(determinant) <= kMatrixDeterminantTolerance) {
            return false;
        }
        const Real inverseDeterminant = 1.0F / determinant;
        const Vec3 c0 = Cross(columns[1], columns[2]) * inverseDeterminant;
        const Vec3 c1 = Cross(columns[2], columns[0]) * inverseDeterminant;
        const Vec3 c2 = Cross(columns[0], columns[1]) * inverseDeterminant;
        // Row i of the inverse consists of cofactor column i; transpose to columns.
        out = Mat3{Vec3{c0.x, c1.x, c2.x}, Vec3{c0.y, c1.y, c2.y}, Vec3{c0.z, c1.z, c2.z}};
        return true;
    }
};

[[nodiscard]] constexpr Mat3 operator*(Real scalar, const Mat3& matrix) noexcept {
    return matrix * scalar;
}

} // namespace vectors
