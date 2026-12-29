#include "vectors/dynamics/material.hpp"

#include <cmath>

namespace vectors {

MaterialResult MakeMaterial(Real friction, Real restitution) noexcept {
    MaterialResult result{};
    if (!std::isfinite(friction) || !std::isfinite(restitution)) {
        result.error = MaterialError::NonFiniteValue;
        return result;
    }
    if (friction < 0.0F) {
        result.error = MaterialError::InvalidFriction;
        return result;
    }
    if (restitution < 0.0F || restitution > 1.0F) {
        result.error = MaterialError::InvalidRestitution;
        return result;
    }

    result.material.friction = friction;
    result.material.restitution = restitution;
    return result;
}

bool IsValidMaterial(const Material& material) noexcept {
    return std::isfinite(material.friction) && std::isfinite(material.restitution) &&
           material.friction >= 0.0F && material.restitution >= 0.0F &&
           material.restitution <= 1.0F;
}

Real MixFriction(const Material& a, const Material& b) noexcept {
    return std::sqrt(a.friction * b.friction);
}

Real MixRestitution(const Material& a, const Material& b) noexcept {
    return a.restitution > b.restitution ? a.restitution : b.restitution;
}

const char* MaterialErrorName(MaterialError error) noexcept {
    switch (error) {
    case MaterialError::None:
        return "none";
    case MaterialError::NonFiniteValue:
        return "non-finite value";
    case MaterialError::InvalidFriction:
        return "invalid friction";
    case MaterialError::InvalidRestitution:
        return "invalid restitution";
    }
    return "unknown material error";
}

} // namespace vectors
