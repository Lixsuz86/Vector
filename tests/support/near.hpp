#pragma once

#include <cmath>

#include <vectors/math/real.hpp>

namespace vectors::tests {

/// Independent double-precision oracle for approximating single-precision values.
[[nodiscard]] inline bool Near(Real actual, Real expected, Real tolerance) noexcept {
    return std::fabs(static_cast<double>(actual) - static_cast<double>(expected)) <=
           static_cast<double>(tolerance);
}

} // namespace vectors::tests
