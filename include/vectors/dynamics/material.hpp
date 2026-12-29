#pragma once

#include "vectors/math/real.hpp"

#include <cstdint>

namespace vectors {

/// Default Coulomb friction coefficient for a newly constructed material.
inline constexpr Real kDefaultFriction = 0.5F;

/// Default coefficient of restitution for a newly constructed material.
inline constexpr Real kDefaultRestitution = 0.0F;

/// Surface material properties used when two bodies touch.
///
/// Friction must be non-negative; restitution must lie in [0, 1].
/// Mixing follows the project convention: restitution takes the maximum of
/// the pair and friction takes sqrt(frictionA * frictionB).
struct Material {
    Real friction = kDefaultFriction;
    Real restitution = kDefaultRestitution;
};

enum class MaterialError : std::uint8_t {
    None,
    NonFiniteValue,
    InvalidFriction,
    InvalidRestitution,
};

struct MaterialResult {
    Material material{};
    MaterialError error = MaterialError::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == MaterialError::None;
    }
};

[[nodiscard]] MaterialResult MakeMaterial(Real friction, Real restitution) noexcept;

[[nodiscard]] bool IsValidMaterial(const Material& material) noexcept;

[[nodiscard]] Real MixFriction(const Material& a, const Material& b) noexcept;

[[nodiscard]] Real MixRestitution(const Material& a, const Material& b) noexcept;

[[nodiscard]] const char* MaterialErrorName(MaterialError error) noexcept;

} // namespace vectors
