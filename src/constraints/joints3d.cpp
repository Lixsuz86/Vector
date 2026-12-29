#include "vectors/constraints/joints3d.hpp"

namespace vectors {

const char* Joint3ErrorName(Joint3Error error) noexcept {
    switch (error) {
    case Joint3Error::None:
        return "none";
    case Joint3Error::InvalidBody:
        return "invalid body";
    case Joint3Error::SameBody:
        return "same body";
    case Joint3Error::InvalidParameter:
        return "invalid joint parameter";
    case Joint3Error::HandleExhausted:
        return "joint handle space exhausted";
    }
    return "unknown joint error";
}

} // namespace vectors
