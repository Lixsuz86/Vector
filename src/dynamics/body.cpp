#include "vectors/dynamics/body.hpp"

namespace vectors {

const char* BodyErrorName(BodyError error) noexcept {
    switch (error) {
    case BodyError::None:
        return "none";
    case BodyError::InvalidShape:
        return "invalid shape";
    case BodyError::InvalidMaterial:
        return "invalid material";
    case BodyError::InvalidDensity:
        return "invalid density";
    case BodyError::InvalidDamping:
        return "invalid damping";
    case BodyError::InvalidTransform:
        return "invalid transform";
    case BodyError::InvalidVelocity:
        return "invalid velocity";
    case BodyError::HandleExhausted:
        return "body handle space exhausted";
    }
    return "unknown body error";
}

} // namespace vectors
