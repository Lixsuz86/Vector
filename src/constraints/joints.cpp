#include "vectors/constraints/joints.hpp"

namespace vectors {

const char* JointErrorName(JointError error) noexcept {
    switch (error) {
    case JointError::None:
        return "none";
    case JointError::InvalidBody:
        return "invalid body";
    case JointError::SameBody:
        return "same body";
    case JointError::InvalidParameter:
        return "invalid joint parameter";
    case JointError::HandleExhausted:
        return "joint handle space exhausted";
    }
    return "unknown joint error";
}

} // namespace vectors
