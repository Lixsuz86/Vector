#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <type_traits>

#include <vectors/math/aabb3.hpp>
#include <vectors/math/basis3.hpp>
#include <vectors/math/mat3.hpp>
#include <vectors/math/quat.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/transform3.hpp>
#include <vectors/math/vec3.hpp>

#include "near.hpp"

namespace {

using vectors::AABB3;
using vectors::BuildOrthonormalBasis;
using vectors::Cross;
using vectors::Dot;
using vectors::kAngleTolerance;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::Mat3;
using vectors::OrthonormalBasis3;
using vectors::Quat;
using vectors::Real;
using vectors::Transform3;
using vectors::Vec3;
using vectors::tests::Near;

static_assert(std::is_trivially_copyable_v<Vec3>, "Vec3 must stay a value type");
static_assert(std::is_standard_layout_v<Vec3>, "Vec3 must stay standard layout");
static_assert(sizeof(Vec3) == 3U * sizeof(Real), "Vec3 must not carry extra fields");
static_assert(std::is_trivially_copyable_v<Mat3>, "Mat3 must stay a value type");

[[nodiscard]] bool NearVec(const Vec3& actual, const Vec3& expected, Real tolerance) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance) &&
           Near(actual.z, expected.z, tolerance);
}

} // namespace

TEST_CASE("Vec3 arithmetic and right-handed products match analytic values", "[math][vec3]") {
    const Vec3 a{3.0F, -4.0F, 12.0F};
    const Vec3 b{1.0F, 2.0F, 2.0F};

    REQUIRE(NearVec(a + b, Vec3{4.0F, -2.0F, 14.0F}, kMathTolerance));
    REQUIRE(NearVec(a - b, Vec3{2.0F, -6.0F, 10.0F}, kMathTolerance));
    REQUIRE(NearVec(-a, Vec3{-3.0F, 4.0F, -12.0F}, kMathTolerance));
    REQUIRE(NearVec(a * 0.5F, Vec3{1.5F, -2.0F, 6.0F}, kMathTolerance));
    REQUIRE(NearVec(2.0F * a, Vec3{6.0F, -8.0F, 24.0F}, kMathTolerance));
    REQUIRE(NearVec(a / 2.0F, Vec3{1.5F, -2.0F, 6.0F}, kMathTolerance));

    Vec3 mutableValue = a;
    mutableValue += b;
    mutableValue -= b;
    mutableValue *= 2.0F;
    mutableValue /= 2.0F;
    REQUIRE(NearVec(mutableValue, a, kMathTolerance));

    REQUIRE(Near(a.Length(), 13.0F, kMathTolerance));
    REQUIRE(Near(a.LengthSquared(), 169.0F, kMathTolerance));
    REQUIRE(Near(Dot(a, b), 19.0F, kMathTolerance));

    // Right-handed rule: +X x +Y = +Z, +Y x +Z = +X, +Z x +X = +Y.
    REQUIRE(NearVec(Cross(Vec3{1.0F, 0.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F}), Vec3{0.0F, 0.0F, 1.0F},
                    kMathTolerance));
    REQUIRE(NearVec(Cross(Vec3{0.0F, 1.0F, 0.0F}, Vec3{0.0F, 0.0F, 1.0F}), Vec3{1.0F, 0.0F, 0.0F},
                    kMathTolerance));
    REQUIRE(NearVec(Cross(Vec3{0.0F, 0.0F, 1.0F}, Vec3{1.0F, 0.0F, 0.0F}), Vec3{0.0F, 1.0F, 0.0F},
                    kMathTolerance));
    REQUIRE(NearVec(Cross(a, b), Vec3{-32.0F, 6.0F, 10.0F}, kMathTolerance));

    const Vec3 unit = a.NormalizedOrZero();
    REQUIRE(Near(unit.Length(), 1.0F, kMathTolerance));
    REQUIRE(NearVec(Vec3{}.NormalizedOrZero(), Vec3{}, 0.0F));

    REQUIRE(NearVec(vectors::ComponentAbs(Vec3{-1.0F, 2.0F, -3.0F}), Vec3{1.0F, 2.0F, 3.0F}, 0.0F));
    REQUIRE(NearVec(vectors::ComponentMultiply(Vec3{2.0F, 3.0F, -2.0F}, Vec3{-1.0F, 4.0F, 5.0F}),
                    Vec3{-2.0F, 12.0F, -10.0F}, 0.0F));
    REQUIRE(NearVec(vectors::ComponentMax(Vec3{1.0F, 5.0F, -2.0F}, Vec3{2.0F, 3.0F, -4.0F}),
                    Vec3{2.0F, 5.0F, -2.0F}, 0.0F));
    REQUIRE(NearVec(vectors::ComponentMin(Vec3{1.0F, 5.0F, -2.0F}, Vec3{2.0F, 3.0F, -4.0F}),
                    Vec3{1.0F, 3.0F, -4.0F}, 0.0F));
}

TEST_CASE("Mat3 multiplication, transpose and inverse follow column convention", "[math][mat3]") {
    const Mat3 identity = Mat3::Identity();
    const Vec3 vector{1.0F, 2.0F, 3.0F};
    REQUIRE(NearVec(identity * vector, vector, 0.0F));

    const Mat3 rotationDegrees{Vec3{0.0F, 1.0F, 0.0F}, Vec3{-1.0F, 0.0F, 0.0F},
                               Vec3{0.0F, 0.0F, 1.0F}};
    REQUIRE(
        NearVec(rotationDegrees * Vec3{1.0F, 0.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F}, kMathTolerance));
    REQUIRE(NearVec(rotationDegrees.Transposed() * Vec3{0.0F, 1.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F},
                    kMathTolerance));
    REQUIRE(Near(rotationDegrees.Determinant(), 1.0F, kMathTolerance));
    REQUIRE(Near(rotationDegrees.Trace(), 1.0F, kMathTolerance));

    const Mat3 matrix{Vec3{2.0F, 1.0F, 0.0F}, Vec3{1.0F, 3.0F, 1.0F}, Vec3{0.0F, 1.0F, 4.0F}};
    Mat3 inverse{};
    REQUIRE(matrix.TryInverse(inverse));
    const Mat3 product = matrix * inverse;
    const Mat3 expectedIdentity = Mat3::Identity();
    for (int column = 0; column < 3; ++column) {
        REQUIRE(NearVec(product.columns[static_cast<std::size_t>(column)],
                        expectedIdentity.columns[static_cast<std::size_t>(column)],
                        kMathTolerance));
    }

    const Mat3 singular{Vec3{1.0F, 2.0F, 3.0F}, Vec3{2.0F, 4.0F, 6.0F}, Vec3{0.0F, 1.0F, 0.0F}};
    Mat3 unchanged{};
    const Mat3 marker = Mat3::Diagonal(Vec3{7.0F, 8.0F, 9.0F});
    unchanged = marker;
    REQUIRE_FALSE(singular.TryInverse(unchanged));
    REQUIRE(NearVec(unchanged.columns[0], marker.columns[0], 0.0F));

    const Mat3 diagonal = Mat3::Diagonal(Vec3{2.0F, 3.0F, 4.0F});
    REQUIRE(NearVec(diagonal * Vec3{1.0F, 1.0F, 1.0F}, Vec3{2.0F, 3.0F, 4.0F}, 0.0F));
    REQUIRE(NearVec((matrix + matrix).columns[0], matrix.columns[0] * 2.0F, 0.0F));
    REQUIRE(NearVec((matrix - matrix).columns[0], Vec3{}, 0.0F));
}

TEST_CASE("Quat follows right-hand rule and round-trips rotations", "[math][quat]") {
    const Quat identity{};
    REQUIRE(
        NearVec(identity.Rotate(Vec3{1.0F, 2.0F, 3.0F}), Vec3{1.0F, 2.0F, 3.0F}, kMathTolerance));

    // Positive +90 degree rotation about +Z maps +X to +Y.
    const Quat aboutZ = Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kHalfPi);
    REQUIRE(NearVec(aboutZ.Rotate(Vec3{1.0F, 0.0F, 0.0F}), Vec3{0.0F, 1.0F, 0.0F}, kMathTolerance));
    // Positive +90 degree rotation about +X maps +Y to +Z.
    const Quat aboutX = Quat::FromAxisAngle(Vec3{1.0F, 0.0F, 0.0F}, kHalfPi);
    REQUIRE(NearVec(aboutX.Rotate(Vec3{0.0F, 1.0F, 0.0F}), Vec3{0.0F, 0.0F, 1.0F}, kMathTolerance));
    // Positive +90 degree rotation about +Y maps +Z to +X.
    const Quat aboutY = Quat::FromAxisAngle(Vec3{0.0F, 1.0F, 0.0F}, kHalfPi);
    REQUIRE(NearVec(aboutY.Rotate(Vec3{0.0F, 0.0F, 1.0F}), Vec3{1.0F, 0.0F, 0.0F}, kMathTolerance));

    // Composition (a * b) applies b first, then a: X -> Y (b) -> Z (a).
    const Quat combined = aboutX * aboutZ;
    REQUIRE(
        NearVec(combined.Rotate(Vec3{1.0F, 0.0F, 0.0F}), Vec3{0.0F, 0.0F, 1.0F}, kMathTolerance));

    const Vec3 axis = Vec3{1.0F, 2.0F, -1.0F}.NormalizedOrZero();
    const Quat rotation = Quat::FromAxisAngle(axis, 0.7F);
    const Mat3 matrix = rotation.ToMat3();
    const Vec3 point{0.3F, -1.2F, 0.8F};
    REQUIRE(NearVec(rotation.Rotate(point), matrix * point, kMathTolerance));
    REQUIRE(NearVec(rotation.Rotate(point), rotation * point, kMathTolerance));

    const Quat roundTrip = Quat::FromRotationMatrix(matrix);
    const Quat difference = roundTrip.Conjugate() * rotation;
    REQUIRE(std::fabs(difference.w) >= 1.0F - kMathTolerance);
    REQUIRE(NearVec(roundTrip.Rotate(point), rotation.Rotate(point), kMathTolerance));

    const Quat inverseProduct = rotation * rotation.Inverse();
    REQUIRE(Near(inverseProduct.w, 1.0F, kMathTolerance));
    REQUIRE(Near(std::fabs(inverseProduct.x) + std::fabs(inverseProduct.y) +
                     std::fabs(inverseProduct.z),
                 0.0F, kMathTolerance));

    // Degenerate inputs must not produce NaNs.
    const Quat degenerate = Quat::FromAxisAngle(Vec3{}, 1.0F);
    REQUIRE(Near(degenerate.w, 1.0F, 0.0F));
    const Quat zeroNormalized = Quat{0.0F, 0.0F, 0.0F, 0.0F}.Normalized();
    REQUIRE(Near(zeroNormalized.w, 1.0F, 0.0F));
    REQUIRE(Near(rotation.Rotate(rotation.Inverse().Rotate(point)).x, point.x, kMathTolerance));
    REQUIRE(Near(rotation.Rotate(rotation.Inverse().Rotate(point)).y, point.y, kMathTolerance));
    REQUIRE(Near(rotation.Rotate(rotation.Inverse().Rotate(point)).z, point.z, kMathTolerance));
}

TEST_CASE("Transform3 composes, inverts and round-trips points", "[math][transform3]") {
    const Quat rotationA = Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, 0.5F);
    const Quat rotationB = Quat::FromAxisAngle(Vec3{1.0F, 0.0F, 0.0F}, -0.3F);
    const Transform3 a{rotationA, Vec3{1.0F, 2.0F, -3.0F}};
    const Transform3 b{rotationB, Vec3{-0.5F, 4.0F, 1.5F}};
    const Vec3 point{2.0F, -1.0F, 0.25F};

    const Vec3 transformed = a.TransformPoint(point);
    REQUIRE(NearVec(a.InverseTransformPoint(transformed), point, kMathTolerance));
    REQUIRE(NearVec(a.TransformVector(point), rotationA.Rotate(point), kMathTolerance));
    REQUIRE(NearVec(a.InverseTransformVector(a.TransformVector(point)), point, kMathTolerance));

    const Transform3 combined = a * b;
    REQUIRE(NearVec(combined.TransformPoint(point), a.TransformPoint(b.TransformPoint(point)),
                    kMathTolerance));
    REQUIRE(NearVec(combined.TransformPoint(point), combined * point, kMathTolerance));

    const Transform3 inverse = a.Inverse();
    REQUIRE(NearVec((inverse * a).TransformPoint(point), point, kMathTolerance));
    REQUIRE(NearVec((a * inverse).TransformPoint(point), point, kMathTolerance));
}

TEST_CASE("Orthonormal basis is right-handed and AABB3 predicates are inclusive",
          "[math][basis3][aabb3]") {
    const Vec3 directions[] = {Vec3{0.0F, 1.0F, 0.0F},  Vec3{1.0F, 0.0F, 0.0F},
                               Vec3{0.0F, 0.0F, 1.0F},  Vec3{-1.0F, 2.0F, -3.0F},
                               Vec3{0.0F, -1.0F, 0.0F}, Vec3{}};
    for (const Vec3& direction : directions) {
        const OrthonormalBasis3 basis = BuildOrthonormalBasis(direction);
        REQUIRE(Near(basis.normal.Length(), 1.0F, kMathTolerance));
        REQUIRE(Near(basis.tangent.Length(), 1.0F, kMathTolerance));
        REQUIRE(Near(basis.bitangent.Length(), 1.0F, kMathTolerance));
        REQUIRE(Near(Dot(basis.tangent, basis.bitangent), 0.0F, kMathTolerance));
        REQUIRE(Near(Dot(basis.tangent, basis.normal), 0.0F, kMathTolerance));
        REQUIRE(Near(Dot(basis.bitangent, basis.normal), 0.0F, kMathTolerance));
        REQUIRE(NearVec(Cross(basis.tangent, basis.bitangent), basis.normal, kMathTolerance));
        REQUIRE((std::isfinite(basis.tangent.x) && std::isfinite(basis.bitangent.y)));
    }
    const OrthonormalBasis3 zeroBasis = BuildOrthonormalBasis(Vec3{});
    REQUIRE(NearVec(zeroBasis.normal, Vec3{0.0F, 0.0F, 1.0F}, kMathTolerance));

    const AABB3 box{Vec3{-1.0F, -2.0F, -3.0F}, Vec3{1.0F, 2.0F, 3.0F}};
    REQUIRE(box.Contains(Vec3{1.0F, 2.0F, 3.0F}));
    REQUIRE(box.Contains(Vec3{-1.0F, 0.0F, 0.0F}));
    REQUIRE_FALSE(box.Contains(Vec3{1.01F, 0.0F, 0.0F}));

    const AABB3 touching{Vec3{1.0F, -1.0F, -1.0F}, Vec3{2.0F, 1.0F, 1.0F}};
    REQUIRE(box.Overlaps(touching));
    REQUIRE_FALSE(touching.Contains(Vec3{0.9F, 0.0F, 0.0F}));
    const AABB3 inner{Vec3{-0.5F, -0.5F, -0.5F}, Vec3{0.5F, 0.5F, 0.5F}};
    REQUIRE(box.Contains(inner));
    const AABB3 merged = box.Merged(touching);
    REQUIRE(NearVec(merged.min, Vec3{-1.0F, -2.0F, -3.0F}, 0.0F));
    REQUIRE(NearVec(merged.max, Vec3{2.0F, 2.0F, 3.0F}, 0.0F));
    const AABB3 expanded = box.Expanded(0.5F);
    REQUIRE(NearVec(expanded.min, Vec3{-1.5F, -2.5F, -3.5F}, kMathTolerance));
    REQUIRE(NearVec(expanded.max, Vec3{1.5F, 2.5F, 3.5F}, kMathTolerance));
    REQUIRE(NearVec(box.Center(), Vec3{}, kMathTolerance));
    REQUIRE(NearVec(box.Extents(), Vec3{1.0F, 2.0F, 3.0F}, kMathTolerance));
}
