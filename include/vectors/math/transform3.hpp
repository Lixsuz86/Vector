#pragma once

#include "vectors/math/quat.hpp"
#include "vectors/math/vec3.hpp"

namespace vectors {

/// Rigid 3D transform: rotation followed by translation.
///
/// A point p is mapped to Rotation() * p + Translation(). Composition follows
/// function order: (a * b) applied to p equals a applied to b applied to p.
class Transform3 {
public:
    constexpr Transform3() noexcept = default;

    Transform3(const Quat& rotation, const Vec3& translation) noexcept
        : rotation_(rotation.Normalized()), translation_(translation) {}

    [[nodiscard]] constexpr const Quat& Rotation() const noexcept {
        return rotation_;
    }

    [[nodiscard]] constexpr const Vec3& Translation() const noexcept {
        return translation_;
    }

    [[nodiscard]] constexpr Vec3 TransformPoint(const Vec3& point) const noexcept {
        return rotation_.Rotate(point) + translation_;
    }

    /// Transforms a direction (ignores translation).
    [[nodiscard]] constexpr Vec3 TransformVector(const Vec3& vector) const noexcept {
        return rotation_.Rotate(vector);
    }

    [[nodiscard]] constexpr Vec3 InverseTransformPoint(const Vec3& point) const noexcept {
        return rotation_.Conjugate().Rotate(point - translation_);
    }

    [[nodiscard]] constexpr Vec3 InverseTransformVector(const Vec3& vector) const noexcept {
        return rotation_.Conjugate().Rotate(vector);
    }

    [[nodiscard]] Transform3 Inverse() const noexcept {
        const Quat inverseRotation = rotation_.Conjugate();
        return Transform3{inverseRotation, inverseRotation.Rotate(-translation_)};
    }

    /// Composes two transforms: (a * b) applies b first, then a.
    [[nodiscard]] Transform3 operator*(const Transform3& rhs) const noexcept {
        return Transform3{rotation_ * rhs.rotation_,
                          rotation_.Rotate(rhs.translation_) + translation_};
    }

    [[nodiscard]] constexpr Vec3 operator*(const Vec3& point) const noexcept {
        return TransformPoint(point);
    }

private:
    Quat rotation_{};
    Vec3 translation_{};
};

} // namespace vectors
