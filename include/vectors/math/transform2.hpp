#pragma once

#include "vectors/math/rot2.hpp"
#include "vectors/math/vec2.hpp"

namespace vectors {

/// Rigid 2D transform: rotation followed by translation.
///
/// A point p is mapped to Rotation() * p + Translation(). Composition follows
/// function order: (a * b) applied to p equals a applied to b applied to p.
class Transform2 {
public:
    constexpr Transform2() noexcept = default;

    constexpr Transform2(const Rot2& rotation, const Vec2& translation) noexcept
        : rotation_(rotation), translation_(translation) {}

    [[nodiscard]] constexpr const Rot2& Rotation() const noexcept {
        return rotation_;
    }

    [[nodiscard]] constexpr const Vec2& Translation() const noexcept {
        return translation_;
    }

    [[nodiscard]] constexpr Vec2 TransformPoint(const Vec2& point) const noexcept {
        return rotation_ * point + translation_;
    }

    [[nodiscard]] constexpr Vec2 InverseTransformPoint(const Vec2& point) const noexcept {
        return rotation_.Inverse() * (point - translation_);
    }

    /// Returns the inverse transform such that Inverse() * *this is identity.
    [[nodiscard]] constexpr Transform2 Inverse() const noexcept {
        const Rot2 inverseRotation = rotation_.Inverse();
        return Transform2{inverseRotation, -(inverseRotation * translation_)};
    }

    /// Composes two transforms: (a * b) applies b first, then a.
    [[nodiscard]] constexpr Transform2 operator*(const Transform2& rhs) const noexcept {
        return Transform2{rotation_ * rhs.rotation_, rotation_ * rhs.translation_ + translation_};
    }

    [[nodiscard]] constexpr Vec2 operator*(const Vec2& point) const noexcept {
        return TransformPoint(point);
    }

private:
    Rot2 rotation_{};
    Vec2 translation_{};
};

} // namespace vectors
