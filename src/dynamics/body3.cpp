#include "vectors/dynamics/body3.hpp"

namespace vectors {

const char* Body3ErrorName(Body3Error error) noexcept {
    switch (error) {
    case Body3Error::None:
        return "none";
    case Body3Error::InvalidShape:
        return "invalid shape";
    case Body3Error::InvalidMaterial:
        return "invalid material";
    case Body3Error::InvalidDensity:
        return "invalid density";
    case Body3Error::InvalidDamping:
        return "invalid damping";
    case Body3Error::InvalidTransform:
        return "invalid transform";
    case Body3Error::InvalidVelocity:
        return "invalid velocity";
    case Body3Error::HandleExhausted:
        return "body handle space exhausted";
    }
    return "unknown body error";
}

} // namespace vectors
