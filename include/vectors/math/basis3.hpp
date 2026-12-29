#pragma once

#include "vectors/math/vec3.hpp"

namespace vectors {

/// Right-handed orthonormal basis: tangent x bitangent = normal.
struct OrthonormalBasis3 {
    Vec3 tangent{};
    Vec3 bitangent{};
    Vec3 normal{};
};

/// Builds a right-handed orthonormal basis whose normal is the normalized input.
/// A zero or non-finite input yields the canonical +Z basis.
[[nodiscard]] inline OrthonormalBasis3 BuildOrthonormalBasis(const Vec3& normal) noexcept {
    Vec3 unitNormal = normal.NormalizedOrZero();
    if (!std::isfinite(unitNormal.x) || !std::isfinite(unitNormal.y) ||
        !std::isfinite(unitNormal.z) || unitNormal.LengthSquared() <= 0.0F) {
        return OrthonormalBasis3{Vec3{1.0F, 0.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F},
                                 Vec3{0.0F, 0.0F, 1.0F}};
    }
    const Real absoluteX = unitNormal.x >= 0.0F ? unitNormal.x : -unitNormal.x;
    const Vec3 helper = absoluteX < 0.9F ? Vec3{1.0F, 0.0F, 0.0F} : Vec3{0.0F, 1.0F, 0.0F};
    const Vec3 tangent = Cross(helper, unitNormal).NormalizedOrZero();
    const Vec3 bitangent = Cross(unitNormal, tangent);
    return OrthonormalBasis3{tangent, bitangent, unitNormal};
}

} // namespace vectors
