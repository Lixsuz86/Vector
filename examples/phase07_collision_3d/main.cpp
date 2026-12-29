#include "check_harness.hpp"
#include "deterministic_rng.hpp"

#include "vectors/collision/broadphase3.hpp"
#include "vectors/collision/contact_manifold.hpp"
#include "vectors/collision/contact_manifold3d.hpp"
#include "vectors/collision/mass_properties3d.hpp"
#include "vectors/collision/narrowphase3d.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/aabb3.hpp"
#include "vectors/math/basis3.hpp"
#include "vectors/math/mat3.hpp"
#include "vectors/math/quat.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using vectors::AABB3;
using vectors::Broadphase3;
using vectors::BuildOrthonormalBasis;
using vectors::Collide;
using vectors::CollideDetailed;
using vectors::CollisionResult3;
using vectors::ComputeMassProperties;
using vectors::ContactManifold3;
using vectors::ContactPoint3;
using vectors::Cross;
using vectors::Dot;
using vectors::FeatureKind3;
using vectors::FeatureKind3Of;
using vectors::IsValidShape3;
using vectors::kContactTolerance;
using vectors::kEpaMaxIterations;
using vectors::kGjkMaxIterations;
using vectors::kHalfPi;
using vectors::kMaxManifoldPoints3;
using vectors::kPi;
using vectors::MakeBox3;
using vectors::MakeCapsule;
using vectors::MakeConvexHull;
using vectors::MakeSphere;
using vectors::MassProperties3;
using vectors::Mat3;
using vectors::NarrowphasePath3;
using vectors::PairKey;
using vectors::Quat;
using vectors::Real;
using vectors::Shape3;
using vectors::Shape3Error;
using vectors::SupportPoint;
using vectors::Transform3;
using vectors::Vec3;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;

// Named tolerances for Phase 7 checks.
constexpr Real kRoundTripTolerance = 2.0e-4F;
constexpr Real kAnalyticTolerance = 1.0e-4F;
constexpr Real kFlipPositionTolerance = 5.0e-4F;
constexpr Real kFlipPenetrationTolerance = 1.0e-4F;
constexpr Real kFlipNormalDotTolerance = -0.999F;
constexpr Real kGjkEpaDepthTolerance = 2.0e-3F;
constexpr Real kGjkEpaNormalDotTolerance = 0.995F;
constexpr Real kMassRelativeTolerance = 2.0e-3F;
constexpr Real kHullBoxInertiaTolerance = 1.0e-2F;
constexpr Real kDeepOverlapMinimumDepth = 100.0F * kContactTolerance;
constexpr int kRoundTripSamples = 48;
constexpr int kSphereSphereSamples = 120;
constexpr int kBoxBoxSamples = 100;
constexpr int kGjkEpaSamples = 36;
constexpr int kFlipSamples = 160;
constexpr int kBroadphaseProxyCount = 120;
constexpr int kNoNanSamples = 260;

constexpr std::uint64_t kSeedRoundTrip = 0x10070001ULL;
constexpr std::uint64_t kSeedSphereSphere = 0x10070002ULL;
constexpr std::uint64_t kSeedBoxBox = 0x10070004ULL;
constexpr std::uint64_t kSeedGjkEpa = 0x10070005ULL;
constexpr std::uint64_t kSeedFlip = 0x10070007ULL;
constexpr std::uint64_t kSeedBroadphase = 0x10070008ULL;
constexpr std::uint64_t kSeedNoNan = 0x10070009ULL;
constexpr std::uint64_t kSeedEpaCap = 0x1007000AULL;

bool IsFiniteVec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

class Checker {
public:
    bool NearValue(std::string_view label, Real actual, Real expected, Real tolerance) {
        const Real difference = std::fabs(actual - expected);
        if (std::isfinite(actual) && difference <= tolerance) {
            return true;
        }
        FailWith(std::string(label) + ": expected " + std::to_string(expected) + " +/- " +
                 std::to_string(tolerance) + ", got " + std::to_string(actual));
        return false;
    }

    bool NearVec(std::string_view label, const Vec3& actual, const Vec3& expected, Real tolerance) {
        if (!IsFiniteVec(actual)) {
            FailWith(std::string(label) + ": non-finite vector");
            return false;
        }
        return NearValue(std::string(label) + ".x", actual.x, expected.x, tolerance) &&
               NearValue(std::string(label) + ".y", actual.y, expected.y, tolerance) &&
               NearValue(std::string(label) + ".z", actual.z, expected.z, tolerance);
    }

    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        FailWith(std::string(label) + " evaluated false");
        return false;
    }

    bool AtLeast(std::string_view label, Real actual, Real minimum) {
        if (std::isfinite(actual) && actual >= minimum) {
            return true;
        }
        FailWith(std::string(label) + ": expected >= " + std::to_string(minimum) + ", got " +
                 std::to_string(actual));
        return false;
    }

    [[nodiscard]] bool Ok() const noexcept {
        return failure_.empty();
    }

    [[nodiscard]] const std::string& Failure() const noexcept {
        return failure_;
    }

private:
    void FailWith(std::string message) {
        if (failure_.empty()) {
            failure_ = std::move(message);
        }
    }

    std::string failure_;
};

CheckResult ExpectChecker(const Checker& checker, std::string detail) {
    if (!checker.Ok()) {
        return Fail(checker.Failure());
    }
    return Pass(std::move(detail));
}

Real RangeReal(DeterministicRng& rng, Real minimum, Real maximum) {
    const double unit = rng.NextUnitDouble();
    return static_cast<Real>(static_cast<double>(minimum) +
                             unit * static_cast<double>(maximum - minimum));
}

Vec3 RandomDirection(DeterministicRng& rng) {
    for (int attempt = 0; attempt < 8; ++attempt) {
        const Vec3 candidate{RangeReal(rng, -1.0F, 1.0F), RangeReal(rng, -1.0F, 1.0F),
                             RangeReal(rng, -1.0F, 1.0F)};
        const Real lengthSquared = candidate.LengthSquared();
        if (lengthSquared > 0.05F) {
            return candidate / std::sqrt(lengthSquared);
        }
    }
    return Vec3{1.0F, 0.0F, 0.0F};
}

Quat RandomRotation(DeterministicRng& rng) {
    return Quat::FromAxisAngle(RandomDirection(rng), RangeReal(rng, -kPi, kPi));
}

Transform3 RandomPose(DeterministicRng& rng, const Vec3& center, Real spread) {
    const Vec3 offset{RangeReal(rng, -spread, spread), RangeReal(rng, -spread, spread),
                      RangeReal(rng, -spread, spread)};
    return Transform3{RandomRotation(rng), center + offset};
}

Shape3 SphereShape(Real radius) {
    return MakeSphere(radius).shape;
}

Shape3 BoxShape(const Vec3& halfExtents) {
    return MakeBox3(halfExtents).shape;
}

Shape3 CapsuleShape(Real radius, Real halfHeight) {
    return MakeCapsule(radius, halfHeight).shape;
}

Shape3 BoxHullShape(const Vec3& halfExtents) {
    std::vector<Vec3> points;
    points.reserve(8U);
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                points.push_back(Vec3{static_cast<Real>(sx) * halfExtents.x,
                                      static_cast<Real>(sy) * halfExtents.y,
                                      static_cast<Real>(sz) * halfExtents.z});
            }
        }
    }
    return MakeConvexHull(points).shape;
}

Shape3 OctaHullShape(Real scale) {
    const std::vector<Vec3> points{Vec3{scale, 0.0F, 0.0F}, Vec3{-scale, 0.0F, 0.0F},
                                   Vec3{0.0F, scale, 0.0F}, Vec3{0.0F, -scale, 0.0F},
                                   Vec3{0.0F, 0.0F, scale}, Vec3{0.0F, 0.0F, -scale}};
    return MakeConvexHull(points).shape;
}

Shape3 TetraHullShape(Real scale) {
    const std::vector<Vec3> points{Vec3{scale, scale, scale}, Vec3{scale, -scale, -scale},
                                   Vec3{-scale, scale, -scale}, Vec3{-scale, -scale, scale}};
    return MakeConvexHull(points).shape;
}

Shape3 RandomHullShape(DeterministicRng& rng, Real scale) {
    const std::size_t count = 8U + static_cast<std::size_t>(rng.NextBelow(5U));
    std::vector<Vec3> points;
    points.reserve(count);
    for (std::size_t i = 0U; i < count; ++i) {
        points.push_back(RandomDirection(rng) * RangeReal(rng, 0.65F, 1.0F) * scale);
    }
    const auto result = MakeConvexHull(points);
    if (result.Ok()) {
        return result.shape;
    }
    return OctaHullShape(scale);
}

void CheckManifold(Checker& check, const ContactManifold3& manifold, bool expectTouch) {
    check.True("pointCount <= 4", manifold.pointCount <= kMaxManifoldPoints3);
    check.True("touching state matches", manifold.IsTouching() == expectTouch);
    if (manifold.pointCount == 0U) {
        check.True("empty manifold normal finite", IsFiniteVec(manifold.normal));
        return;
    }
    check.True("normal finite", IsFiniteVec(manifold.normal));
    check.NearValue("normal unit length", manifold.normal.Length(), 1.0F, 1.0e-3F);
    for (std::uint8_t i = 0U; i < manifold.pointCount; ++i) {
        const ContactPoint3& point = manifold.points[i];
        check.True("contact position finite", IsFiniteVec(point.position));
        check.True("contact penetration finite", std::isfinite(point.penetration));
        check.True("contact penetration non-negative", point.penetration >= 0.0F);
        const FeatureKind3 kind = FeatureKind3Of(point.featureId);
        check.True("contact feature kind valid", kind == FeatureKind3::Vertex ||
                                                     kind == FeatureKind3::Edge ||
                                                     kind == FeatureKind3::Face);
    }
}

/* -------------------------------------------------------------------------- */
/* Check 1: vec3_quat_transform3_roundtrip                                    */
/* -------------------------------------------------------------------------- */

CheckResult Vec3QuatTransform3RoundTrip(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedRoundTrip);
    Real maxRotationError = 0.0F;
    Real maxTransformError = 0.0F;
    Real maxBasisError = 0.0F;

    for (int sample = 0; sample < kRoundTripSamples; ++sample) {
        const Quat rotation = RandomRotation(rng);
        const Vec3 point{RangeReal(rng, -5.0F, 5.0F), RangeReal(rng, -5.0F, 5.0F),
                         RangeReal(rng, -5.0F, 5.0F)};
        const Mat3 matrix = rotation.ToMat3();
        const Vec3 rotatedByQuat = rotation.Rotate(point);
        const Vec3 rotatedByMatrix = matrix * point;
        const Real rotationError = (rotatedByQuat - rotatedByMatrix).Length();
        maxRotationError = std::max(maxRotationError, rotationError);
        check.True("quaternion rotation matches matrix", rotationError <= kRoundTripTolerance);

        const Quat fromMatrix = Quat::FromRotationMatrix(matrix);
        const Real matrixQuatError = (fromMatrix.Rotate(point) - rotatedByQuat).Length();
        maxRotationError = std::max(maxRotationError, matrixQuatError);
        check.True("matrix round-trips to quaternion", matrixQuatError <= kRoundTripTolerance);

        const Quat inverseProduct = rotation * rotation.Inverse();
        const Real identityError =
            std::fabs(std::fabs(inverseProduct.w) - 1.0F) +
            std::sqrt(inverseProduct.x * inverseProduct.x + inverseProduct.y * inverseProduct.y +
                      inverseProduct.z * inverseProduct.z);
        check.True("q * q^-1 is identity", identityError <= kRoundTripTolerance);

        // Matrix stays orthonormal with determinant +1.
        const Mat3 shouldBeIdentity = matrix.Transposed() * matrix;
        const Mat3 identity = Mat3::Identity();
        for (std::size_t column = 0U; column < 3U; ++column) {
            const Real columnError =
                (shouldBeIdentity.columns[column] - identity.columns[column]).Length();
            check.True("rotation matrix orthonormal", columnError <= kRoundTripTolerance);
        }
        check.NearValue("rotation matrix determinant", matrix.Determinant(), 1.0F,
                        kRoundTripTolerance);

        // Right-hand cross product contract.
        const Vec3 xAxis = matrix.columns[0];
        const Vec3 yAxis = matrix.columns[1];
        const Vec3 zAxis = matrix.columns[2];
        const Real basisError = (Cross(xAxis, yAxis) - zAxis).Length();
        check.True("basis is right-handed", basisError <= kRoundTripTolerance);

        const vectors::OrthonormalBasis3 basis = BuildOrthonormalBasis(point.NormalizedOrZero());
        const Real orthoError = std::fabs(Dot(basis.tangent, basis.bitangent)) +
                                std::fabs(Dot(basis.tangent, basis.normal)) +
                                std::fabs(Dot(basis.bitangent, basis.normal)) +
                                (Cross(basis.tangent, basis.bitangent) - basis.normal).Length() +
                                std::fabs(basis.normal.Length() - 1.0F);
        maxBasisError = std::max(maxBasisError, orthoError);
        check.True("orthonormal basis is right-handed", orthoError <= kRoundTripTolerance);

        const Vec3 translation{RangeReal(rng, -4.0F, 4.0F), RangeReal(rng, -4.0F, 4.0F),
                               RangeReal(rng, -4.0F, 4.0F)};
        const Transform3 transformA{rotation, translation};
        const Vec3 secondPoint{RangeReal(rng, -4.0F, 4.0F), RangeReal(rng, -4.0F, 4.0F),
                               RangeReal(rng, -4.0F, 4.0F)};
        const Transform3 transformB{RandomRotation(rng), secondPoint};
        const Vec3 transformed = transformA.TransformPoint(point);
        const Real inverseError = (transformA.InverseTransformPoint(transformed) - point).Length();
        const Transform3 composed = transformA * transformB;
        const Real composeError = (composed.TransformPoint(point) -
                                   transformA.TransformPoint(transformB.TransformPoint(point)))
                                      .Length();
        maxTransformError = std::max(maxTransformError, std::max(inverseError, composeError));
        check.True("Transform3 inverse round-trip", inverseError <= kRoundTripTolerance);
        check.True("Transform3 composition order", composeError <= kRoundTripTolerance);

        const Vec3 support = SupportPoint(SphereShape(1.0F), transformA, xAxis);
        const Real supportError = (support - (transformA.Translation() + xAxis)).Length();
        check.True("world support point matches transform", supportError <= kRoundTripTolerance);
    }

    // AABB3 predicates are inclusive on boundaries.
    const AABB3 box{Vec3{-1.0F, -2.0F, -3.0F}, Vec3{1.0F, 2.0F, 3.0F}};
    const AABB3 touching{Vec3{1.0F, -1.0F, -1.0F}, Vec3{2.0F, 1.0F, 1.0F}};
    check.True("AABB3 contains boundary point", box.Contains(Vec3{1.0F, 2.0F, 3.0F}));
    check.True("AABB3 overlaps touching face", box.Overlaps(touching));
    check.True("AABB3 merged", box.Merged(touching).Contains(touching));
    check.True("AABB3 expanded", box.Expanded(0.5F).Contains(Vec3{1.5F, 2.5F, 3.5F}));

    return ExpectChecker(
        check, "48 random rotations/transforms round-tripped (max rotation error " +
                   std::to_string(maxRotationError) + ", max transform error " +
                   std::to_string(maxTransformError) + ", max basis error " +
                   std::to_string(maxBasisError) + ", seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 2: sphere_sphere_analytic_contact                                    */
/* -------------------------------------------------------------------------- */

CheckResult SphereSphereAnalyticContact(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedSphereSphere);

    const Shape3 shapeA = SphereShape(1.0F);
    const Shape3 shapeB = SphereShape(2.0F);
    const Transform3 poseA{};
    const Transform3 poseB{Quat{}, Vec3{2.0F, 0.0F, 0.0F}};
    const CollisionResult3 analytic = CollideDetailed(shapeA, poseA, shapeB, poseB);
    check.True("analytic path selected", analytic.path == NarrowphasePath3::Analytic);
    check.True("touching", analytic.manifold.IsTouching());
    check.NearVec("normal A->B", analytic.manifold.normal, Vec3{1.0F, 0.0F, 0.0F},
                  kAnalyticTolerance);
    check.NearValue("penetration", analytic.manifold.points[0].penetration, 1.0F,
                    kAnalyticTolerance);
    check.NearVec("contact midpoint", analytic.manifold.points[0].position, Vec3{0.5F, 0.0F, 0.0F},
                  kAnalyticTolerance);

    const CollisionResult3 flipped = CollideDetailed(shapeB, poseB, shapeA, poseA);
    check.True("flipped touching", flipped.manifold.IsTouching());
    check.NearVec("flipped normal", flipped.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F},
                  kAnalyticTolerance);
    check.NearValue("flipped penetration", flipped.manifold.points[0].penetration, 1.0F,
                    kAnalyticTolerance);
    check.NearVec("flipped midpoint", flipped.manifold.points[0].position, Vec3{0.5F, 0.0F, 0.0F},
                  kAnalyticTolerance);

    const Transform3 separatedPose{Quat{}, Vec3{3.0F + 5.0F * kContactTolerance, 0.0F, 0.0F}};
    const CollisionResult3 separated = CollideDetailed(shapeA, poseA, shapeB, separatedPose);
    check.True("separated spheres have no manifold", separated.manifold.pointCount == 0U);
    check.True("separated path is none", separated.path == NarrowphasePath3::None);

    const Transform3 touchingPose{Quat{}, Vec3{3.0F + 0.25F * kContactTolerance, 0.0F, 0.0F}};
    const CollisionResult3 touching = CollideDetailed(shapeA, poseA, shapeB, touchingPose);
    check.True("touching tolerance counts as contact", touching.manifold.IsTouching());
    check.NearValue("touching penetration clamped", touching.manifold.points[0].penetration, 0.0F,
                    1.0e-4F);

    const CollisionResult3 concentric = CollideDetailed(shapeA, poseA, shapeB, Transform3{});
    check.True("concentric touching", concentric.manifold.IsTouching());
    check.True("concentric normal finite", IsFiniteVec(concentric.manifold.normal));
    check.NearValue("concentric normal unit", concentric.manifold.normal.Length(), 1.0F, 1.0e-3F);
    check.NearValue("concentric penetration", concentric.manifold.points[0].penetration, 3.0F,
                    kAnalyticTolerance);

    Real maxError = 0.0F;
    int overlappingCount = 0;
    for (int sample = 0; sample < kSphereSphereSamples; ++sample) {
        const Real radiusA = RangeReal(rng, 0.15F, 1.5F);
        const Real radiusB = RangeReal(rng, 0.15F, 2.0F);
        const Real sum = radiusA + radiusB;
        const Vec3 centerA{RangeReal(rng, -2.0F, 2.0F), RangeReal(rng, -2.0F, 2.0F),
                           RangeReal(rng, -2.0F, 2.0F)};
        const Vec3 direction = RandomDirection(rng);
        const Real distance = RangeReal(rng, 0.05F, sum + 0.8F);
        const Vec3 centerB = centerA + direction * distance;
        const Shape3 a = SphereShape(radiusA);
        const Shape3 b = SphereShape(radiusB);
        const auto result =
            CollideDetailed(a, Transform3{Quat{}, centerA}, b, Transform3{Quat{}, centerB});
        const bool shouldTouch = distance <= sum + kContactTolerance;
        check.True("randomized touch classification", result.manifold.IsTouching() == shouldTouch);
        if (!shouldTouch) {
            check.True("separated path none", result.path == NarrowphasePath3::None);
            continue;
        }
        ++overlappingCount;
        check.True("randomized analytic path", result.path == NarrowphasePath3::Analytic);
        const Real expectedPenetration = std::max(0.0F, sum - distance);
        const Real depthError =
            std::fabs(result.manifold.points[0].penetration - expectedPenetration);
        maxError = std::max(maxError, depthError);
        check.True("randomized penetration within tolerance", depthError <= kAnalyticTolerance);
        const Real dot = Dot(result.manifold.normal, direction);
        check.True("randomized normal aligns with center delta", dot >= 0.9999F);
        check.True("randomized contact finite", IsFiniteVec(result.manifold.points[0].position));
    }
    check.True("enough overlapping sphere samples", overlappingCount >= 40);

    return ExpectChecker(check, "analytic extents and " + std::to_string(kSphereSphereSamples) +
                                    " randomized sphere pairs matched (touch " +
                                    std::to_string(overlappingCount) + ", max depth error " +
                                    std::to_string(maxError) +
                                    " m, seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 3: sphere_box_and_capsule_analytic_contacts                          */
/* -------------------------------------------------------------------------- */

CheckResult SphereBoxAndCapsuleAnalyticContacts(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ 0x10070003ULL);

    // Sphere vs rotated box face: sphere placed 0.3 m outside a face with radius 0.5.
    const Real boxAngle = 0.4F;
    const Transform3 boxPose{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, boxAngle),
                             Vec3{1.0F, -0.5F, 2.0F}};
    const Shape3 box = BoxShape(Vec3{1.0F, 2.0F, 1.5F});
    const Vec3 localSphereCenter{1.3F, 0.2F, -0.3F};
    const Vec3 worldSphereCenter = boxPose.TransformPoint(localSphereCenter);
    const auto sphereBox =
        CollideDetailed(SphereShape(0.5F), Transform3{Quat{}, worldSphereCenter}, box, boxPose);
    check.True("sphere-box analytic path", sphereBox.path == NarrowphasePath3::Analytic);
    check.True("sphere-box touching", sphereBox.manifold.IsTouching());
    const Vec3 expectedNormal = boxPose.TransformVector(Vec3{-1.0F, 0.0F, 0.0F}).NormalizedOrZero();
    check.NearVec("sphere-box normal", sphereBox.manifold.normal, expectedNormal,
                  kAnalyticTolerance);
    check.NearValue("sphere-box penetration", sphereBox.manifold.points[0].penetration, 0.2F,
                    kAnalyticTolerance);
    const Vec3 expectedPoint = boxPose.TransformPoint(Vec3{0.9F, 0.2F, -0.3F});
    check.NearVec("sphere-box contact point", sphereBox.manifold.points[0].position, expectedPoint,
                  5.0e-4F);

    const auto sphereBoxFlipped =
        CollideDetailed(box, boxPose, SphereShape(0.5F), Transform3{Quat{}, worldSphereCenter});
    check.True("sphere-box flip touching", sphereBoxFlipped.manifold.IsTouching());
    check.NearVec("sphere-box flip normal", sphereBoxFlipped.manifold.normal, -expectedNormal,
                  kAnalyticTolerance);

    // Sphere vs box corner.
    const Shape3 unitBox = BoxShape(Vec3{1.0F, 1.0F, 1.0F});
    const auto corner = CollideDetailed(
        SphereShape(0.5F), Transform3{Quat{}, Vec3{1.2F, 1.2F, 1.2F}}, unitBox, Transform3{});
    const Real cornerDistance = std::sqrt(3.0F * 0.2F * 0.2F);
    const Real inverseRootThree = 1.0F / std::sqrt(3.0F);
    check.True("sphere-box corner analytic", corner.path == NarrowphasePath3::Analytic);
    check.NearValue("sphere-box corner penetration", corner.manifold.points[0].penetration,
                    0.5F - cornerDistance, kAnalyticTolerance);
    check.NearVec("sphere-box corner normal", corner.manifold.normal,
                  Vec3{-inverseRootThree, -inverseRootThree, -inverseRootThree},
                  kAnalyticTolerance);

    // Sphere contained inside box: depth is radius plus margin to the nearest face.
    const auto contained = CollideDetailed(
        SphereShape(0.5F), Transform3{Quat{}, Vec3{0.5F, 0.0F, 0.0F}}, unitBox, Transform3{});
    check.True("sphere-box containment touching", contained.manifold.IsTouching());
    check.NearVec("sphere-box containment normal", contained.manifold.normal,
                  Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance);
    check.NearValue("sphere-box containment depth", contained.manifold.points[0].penetration, 1.0F,
                    kAnalyticTolerance);

    // Sphere vs capsule side and cap.
    const Shape3 capsule = CapsuleShape(0.5F, 2.0F);
    const auto sphereCapsuleSide = CollideDetailed(
        SphereShape(0.5F), Transform3{Quat{}, Vec3{0.9F, 0.0F, 0.0F}}, capsule, Transform3{});
    check.True("sphere-capsule analytic path",
               sphereCapsuleSide.path == NarrowphasePath3::Analytic);
    check.NearVec("sphere-capsule normal", sphereCapsuleSide.manifold.normal,
                  Vec3{-1.0F, 0.0F, 0.0F}, kAnalyticTolerance);
    check.NearValue("sphere-capsule penetration", sphereCapsuleSide.manifold.points[0].penetration,
                    0.1F, kAnalyticTolerance);
    check.NearVec("sphere-capsule side point", sphereCapsuleSide.manifold.points[0].position,
                  Vec3{0.45F, 0.0F, 0.0F}, kAnalyticTolerance);

    const auto sphereCapsuleCap = CollideDetailed(
        SphereShape(0.5F), Transform3{Quat{}, Vec3{0.0F, 2.9F, 0.0F}}, capsule, Transform3{});
    check.True("sphere-capsule cap touching", sphereCapsuleCap.manifold.IsTouching());
    check.NearVec("sphere-capsule cap normal", sphereCapsuleCap.manifold.normal,
                  Vec3{0.0F, -1.0F, 0.0F}, kAnalyticTolerance);
    check.NearValue("sphere-capsule cap penetration",
                    sphereCapsuleCap.manifold.points[0].penetration, 0.1F, kAnalyticTolerance);

    // Capsule vs capsule parallel and crossing.
    const auto capsuleCapsule =
        CollideDetailed(capsule, Transform3{}, capsule, Transform3{Quat{}, Vec3{0.9F, 0.0F, 0.0F}});
    check.True("capsule-capsule analytic path", capsuleCapsule.path == NarrowphasePath3::Analytic);
    check.NearVec("capsule-capsule normal", capsuleCapsule.manifold.normal, Vec3{1.0F, 0.0F, 0.0F},
                  kAnalyticTolerance);
    check.NearValue("capsule-capsule penetration", capsuleCapsule.manifold.points[0].penetration,
                    0.1F, kAnalyticTolerance);

    const Transform3 crossingPose{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kHalfPi),
                                  Vec3{0.3F, 0.2F, 0.0F}};
    const auto crossing = CollideDetailed(capsule, Transform3{}, capsule, crossingPose);
    CheckManifold(check, crossing.manifold, true);
    check.True("crossing capsule-capsule analytic", crossing.path == NarrowphasePath3::Analytic);

    // Capsule vs box side and rotated capsule/box.
    const auto capsuleBox =
        CollideDetailed(capsule, Transform3{Quat{}, Vec3{1.2F, 0.0F, 0.0F}}, unitBox, Transform3{});
    check.True("capsule-box analytic path", capsuleBox.path == NarrowphasePath3::Analytic);
    check.NearVec("capsule-box normal", capsuleBox.manifold.normal, Vec3{-1.0F, 0.0F, 0.0F},
                  kAnalyticTolerance);
    check.NearValue("capsule-box penetration", capsuleBox.manifold.points[0].penetration, 0.3F,
                    kAnalyticTolerance);
    check.NearVec("capsule-box contact point", capsuleBox.manifold.points[0].position,
                  Vec3{0.85F, 0.0F, 0.0F}, 5.0e-4F);

    const auto capsuleBoxFlipped =
        CollideDetailed(unitBox, Transform3{}, capsule, Transform3{Quat{}, Vec3{1.2F, 0.0F, 0.0F}});
    check.True("capsule-box flip touching", capsuleBoxFlipped.manifold.IsTouching());
    check.NearVec("capsule-box flip normal", capsuleBoxFlipped.manifold.normal,
                  Vec3{1.0F, 0.0F, 0.0F}, kAnalyticTolerance);

    // Randomized sphere-capsule contacts against the segment-distance oracle.
    Real maxError = 0.0F;
    for (int sample = 0; sample < 40; ++sample) {
        const Vec3 center{RangeReal(rng, -1.5F, 1.5F), RangeReal(rng, -1.5F, 1.5F),
                          RangeReal(rng, -1.5F, 1.5F)};
        const Real sphereRadius = RangeReal(rng, 0.2F, 0.7F);
        const Real capsuleRadius = 0.35F;
        const Real halfHeight = 1.0F;
        const Vec3 closestPoint{0.0F, std::clamp(center.y, -halfHeight, halfHeight), 0.0F};
        const Vec3 localDelta = center - closestPoint;
        const Real distance = localDelta.Length();
        const auto result = CollideDetailed(SphereShape(sphereRadius), Transform3{Quat{}, center},
                                            CapsuleShape(capsuleRadius, halfHeight), Transform3{});
        const bool shouldTouch = distance <= sphereRadius + capsuleRadius + kContactTolerance;
        check.True("randomized sphere-capsule touch matches",
                   result.manifold.IsTouching() == shouldTouch);
        if (!shouldTouch) {
            continue;
        }
        const Real expectedPenetration = std::max(0.0F, sphereRadius + capsuleRadius - distance);
        const Real depthError =
            std::fabs(result.manifold.points[0].penetration - expectedPenetration);
        maxError = std::max(maxError, depthError);
        check.True("randomized sphere-capsule depth", depthError <= kAnalyticTolerance);
    }

    return ExpectChecker(
        check,
        "sphere-box, sphere-capsule, capsule-capsule and capsule-box analytic contacts verified "
        "(random sphere-capsule max depth error " +
            std::to_string(maxError) + " m, seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 4: box_box_face_contact_up_to_four_points                            */
/* -------------------------------------------------------------------------- */

CheckResult BoxBoxFaceContactUpToFourPoints(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedBoxBox);
    const Shape3 box = BoxShape(Vec3{1.0F, 1.0F, 1.0F});

    const auto stacked =
        CollideDetailed(box, Transform3{}, box, Transform3{Quat{}, Vec3{0.5F, 1.8F, 0.0F}});
    check.True("box-box analytic path", stacked.path == NarrowphasePath3::Analytic);
    check.True("box-box touching", stacked.manifold.IsTouching());
    check.True("box-box face contact has 4 points", stacked.manifold.pointCount == 4U);
    check.NearVec("box-box normal", stacked.manifold.normal, Vec3{0.0F, 1.0F, 0.0F},
                  kAnalyticTolerance);
    for (std::uint8_t i = 0U; i < stacked.manifold.pointCount; ++i) {
        const ContactPoint3& point = stacked.manifold.points[i];
        check.NearValue("box-box face depth", point.penetration, 0.2F, kAnalyticTolerance);
        check.NearValue("box-box contact plane y", point.position.y, 0.9F, kAnalyticTolerance);
        check.True("box-box point inside overlap rectangle",
                   point.position.x >= -0.5F - kAnalyticTolerance &&
                       point.position.x <= 1.0F + kAnalyticTolerance &&
                       std::fabs(point.position.z) <= 1.0F + kAnalyticTolerance);
    }

    const auto stackedFlipped =
        CollideDetailed(box, Transform3{Quat{}, Vec3{0.5F, 1.8F, 0.0F}}, box, Transform3{});
    check.True("flipped box-box has 4 points",
               stackedFlipped.manifold.pointCount == stacked.manifold.pointCount);
    check.NearVec("flipped box-box normal", stackedFlipped.manifold.normal, Vec3{0.0F, -1.0F, 0.0F},
                  kAnalyticTolerance);
    for (std::uint8_t i = 0U; i < stacked.manifold.pointCount; ++i) {
        check.NearVec("flipped box-box point position", stackedFlipped.manifold.points[i].position,
                      stacked.manifold.points[i].position, kAnalyticTolerance);
        check.NearValue("flipped box-box depth", stackedFlipped.manifold.points[i].penetration,
                        stacked.manifold.points[i].penetration, kAnalyticTolerance);
    }

    // Rotated about Y still gives horizontal face contact reduced to 4 points.
    const Transform3 rotatedPose{Quat::FromAxisAngle(Vec3{0.0F, 1.0F, 0.0F}, kPi * 0.25F),
                                 Vec3{0.2F, 1.8F, -0.1F}};
    const auto rotated = CollideDetailed(box, Transform3{}, box, rotatedPose);
    check.True("rotated box-box touching", rotated.manifold.IsTouching());
    check.True("rotated box-box reduced to 4 points", rotated.manifold.pointCount == 4U);
    check.NearVec("rotated box-box normal", rotated.manifold.normal, Vec3{0.0F, 1.0F, 0.0F},
                  1.0e-3F);

    // Rotated about Z and offset along X: SAT face axis +X, 1..4 clipped points.
    const Transform3 skewedPose{Quat::FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, kPi * 0.25F),
                                Vec3{2.3F, 0.0F, 0.0F}};
    const auto skewed = CollideDetailed(box, Transform3{}, box, skewedPose);
    check.True("skewed box-box touching", skewed.manifold.IsTouching());
    check.True("skewed box-box point count 1..4",
               skewed.manifold.pointCount >= 1U && skewed.manifold.pointCount <= 4U);
    check.NearVec("skewed box-box normal", skewed.manifold.normal, Vec3{1.0F, 0.0F, 0.0F}, 1.0e-3F);
    const Real expectedSkewedDepth = 1.0F + std::sqrt(2.0F) - 2.3F;
    Real skewedMaximum = 0.0F;
    for (std::uint8_t i = 0U; i < skewed.manifold.pointCount; ++i) {
        skewedMaximum = std::max(skewedMaximum, skewed.manifold.points[i].penetration);
    }
    check.NearValue("skewed box-box depth", skewedMaximum, expectedSkewedDepth, 2.0e-3F);

    // Deep concentric overlap remains finite and bounded by 4 points.
    const auto deep = CollideDetailed(box, Transform3{}, box, Transform3{});
    CheckManifold(check, deep.manifold, true);
    check.True("coincident boxes produce 4 points", deep.manifold.pointCount == 4U);
    check.NearValue("coincident boxes depth", deep.manifold.points[0].penetration, 2.0F,
                    kAnalyticTolerance);

    int checkedOverlaps = 0;
    for (int sample = 0; sample < kBoxBoxSamples; ++sample) {
        const Vec3 halfExtentsA{RangeReal(rng, 0.4F, 1.5F), RangeReal(rng, 0.4F, 1.5F),
                                RangeReal(rng, 0.4F, 1.5F)};
        const Vec3 halfExtentsB{RangeReal(rng, 0.4F, 1.5F), RangeReal(rng, 0.4F, 1.5F),
                                RangeReal(rng, 0.4F, 1.5F)};
        const Shape3 shapeA = BoxShape(halfExtentsA);
        const Shape3 shapeB = BoxShape(halfExtentsB);
        const Real minimumHalf =
            std::min(std::min(std::min(halfExtentsA.x, halfExtentsA.y), halfExtentsA.z),
                     std::min(std::min(halfExtentsB.x, halfExtentsB.y), halfExtentsB.z));
        const Vec3 centerA{RangeReal(rng, -2.0F, 2.0F), RangeReal(rng, -2.0F, 2.0F),
                           RangeReal(rng, -2.0F, 2.0F)};
        const Vec3 offset = RandomDirection(rng) * RangeReal(rng, 0.05F, 1.6F * minimumHalf);
        const Transform3 transformA{RandomRotation(rng), centerA};
        const Transform3 transformB{RandomRotation(rng), centerA + offset};
        const auto result = CollideDetailed(shapeA, transformA, shapeB, transformB);
        const auto flipped = CollideDetailed(shapeB, transformB, shapeA, transformA);
        CheckManifold(check, result.manifold, true);
        check.True("randomized box-box stays in 1..4 points",
                   result.manifold.pointCount >= 1U &&
                       result.manifold.pointCount <= kMaxManifoldPoints3);
        CheckManifold(check, flipped.manifold, true);
        check.True("randomized box-box flip point count",
                   flipped.manifold.pointCount == result.manifold.pointCount);
        check.AtLeast("randomized box-box flip normal",
                      -Dot(result.manifold.normal, flipped.manifold.normal), 0.999F);
        for (std::uint8_t i = 0U; i < result.manifold.pointCount; ++i) {
            check.True("randomized box-box flip depth",
                       std::fabs(result.manifold.points[i].penetration -
                                 flipped.manifold.points[i].penetration) <=
                           kFlipPenetrationTolerance);
            check.NearVec("randomized box-box flip point", result.manifold.points[i].position,
                          flipped.manifold.points[i].position, kFlipPositionTolerance);
        }
        ++checkedOverlaps;
    }

    return ExpectChecker(check,
                         "aligned and rotated box-box faces produced up to 4 contact points (4 "
                         "points for stacked/rotated faces, " +
                             std::to_string(checkedOverlaps) +
                             " randomized overlapping pairs kept deterministic symmetry, seed=" +
                             std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 5: gjk_epa_matches_analytic_oracles                                  */
/* -------------------------------------------------------------------------- */

struct BoxSatOracle3 {
    bool found = false;
    bool touching = false;
    Real minimumOverlap = 0.0F;
    Vec3 normal{1.0F, 0.0F, 0.0F};
    std::array<Vec3, 15> candidateNormals{};
    std::array<Real, 15> candidateOverlaps{};
    std::size_t candidateCount = 0U;
};

BoxSatOracle3 ComputeBoxBoxSatOracle3(const Vec3& halfExtentsA, const Transform3& transformA,
                                      const Vec3& halfExtentsB, const Transform3& transformB) {
    BoxSatOracle3 oracle{};
    const Mat3 rotationA = transformA.Rotation().ToMat3();
    const Mat3 rotationB = transformB.Rotation().ToMat3();
    const Vec3 delta = transformB.Translation() - transformA.Translation();
    const auto projectionRadius = [](const Mat3& rotation, const Vec3& halfExtents,
                                     const Vec3& axis) noexcept {
        return std::fabs(Dot(rotation.columns[0], axis)) * halfExtents.x +
               std::fabs(Dot(rotation.columns[1], axis)) * halfExtents.y +
               std::fabs(Dot(rotation.columns[2], axis)) * halfExtents.z;
    };
    const auto testAxis = [&](const Vec3& candidate) noexcept {
        const Real lengthSquared = candidate.LengthSquared();
        if (lengthSquared <= 1.0e-8F) {
            return;
        }
        const Vec3 axis = candidate / std::sqrt(lengthSquared);
        const Real signedDistance = Dot(delta, axis);
        const Real overlap = projectionRadius(rotationA, halfExtentsA, axis) +
                             projectionRadius(rotationB, halfExtentsB, axis) -
                             std::fabs(signedDistance);
        const Vec3 orientedNormal = signedDistance >= 0.0F ? axis : -axis;
        if (oracle.candidateCount < oracle.candidateNormals.size()) {
            oracle.candidateNormals[oracle.candidateCount] = orientedNormal;
            oracle.candidateOverlaps[oracle.candidateCount] = overlap;
            ++oracle.candidateCount;
        }
        if (!oracle.found || overlap < oracle.minimumOverlap) {
            oracle.found = true;
            oracle.minimumOverlap = overlap;
            oracle.normal = orientedNormal;
        }
    };
    for (std::size_t axisIndex = 0U; axisIndex < 3U; ++axisIndex) {
        testAxis(rotationA.columns[axisIndex]);
    }
    for (std::size_t axisIndex = 0U; axisIndex < 3U; ++axisIndex) {
        testAxis(rotationB.columns[axisIndex]);
    }
    for (std::size_t a = 0U; a < 3U; ++a) {
        for (std::size_t b = 0U; b < 3U; ++b) {
            testAxis(Cross(rotationA.columns[a], rotationB.columns[b]));
        }
    }
    oracle.touching = oracle.found && oracle.minimumOverlap >= -kContactTolerance;
    return oracle;
}

CheckResult GjkEpaMatchesAnalyticOracles(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedGjkEpa);
    Real maxSphereDepthError = 0.0F;
    Real maxBoxDepthError = 0.0F;
    Real minimumSphereNormalDot = 1.0F;
    Real minimumBoxNormalDot = 1.0F;

    const Vec3 boxHalfExtents{1.0F, 0.8F, 1.2F};
    const Shape3 hullBox = BoxHullShape(boxHalfExtents);
    const Shape3 box = BoxShape(boxHalfExtents);

    for (int sample = 0; sample < kGjkEpaSamples; ++sample) {
        const Real radius = RangeReal(rng, 0.25F, 0.9F);
        const Vec3 boxCenter{RangeReal(rng, -1.0F, 1.0F), RangeReal(rng, -1.0F, 1.0F),
                             RangeReal(rng, -1.0F, 1.0F)};
        const Quat boxRotation = RandomRotation(rng);
        const Transform3 boxTransform{boxRotation, boxCenter};
        const Vec3 localPlacement{
            RangeReal(rng, -boxHalfExtents.x - radius, boxHalfExtents.x + radius),
            RangeReal(rng, -boxHalfExtents.y - radius, boxHalfExtents.y + radius),
            RangeReal(rng, -boxHalfExtents.z - radius, boxHalfExtents.z + radius)};
        const Vec3 sphereCenter = boxTransform.TransformPoint(localPlacement);
        const Transform3 sphereTransform{Quat{}, sphereCenter};

        const auto hullResult =
            CollideDetailed(SphereShape(radius), sphereTransform, hullBox, boxTransform);
        const auto analyticResult =
            CollideDetailed(SphereShape(radius), sphereTransform, box, boxTransform);
        const bool hullTouches = hullResult.manifold.IsTouching();
        const bool analyticTouches = analyticResult.manifold.IsTouching();
        check.True("hull-sphere touch classification matches analytic",
                   hullTouches == analyticTouches);
        if (hullResult.manifold.pointCount > 0U) {
            check.True("hull-sphere uses GJK/EPA path",
                       hullResult.path == NarrowphasePath3::GjkEpa);
            check.True("hull-sphere GJK iteration cap",
                       hullResult.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
            check.True("hull-sphere EPA iteration cap",
                       hullResult.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
            CheckManifold(check, hullResult.manifold, true);
        } else {
            check.True("hull-sphere empty path none", hullResult.path == NarrowphasePath3::None);
        }
        if (!hullTouches || !analyticTouches) {
            continue;
        }
        const Real hullDepth = hullResult.manifold.points[0].penetration;
        const Real analyticDepth = analyticResult.manifold.points[0].penetration;
        const Real depthError = std::fabs(hullDepth - analyticDepth);
        maxSphereDepthError = std::max(maxSphereDepthError, depthError);
        check.True("hull-sphere depth matches analytic box oracle",
                   depthError <= kGjkEpaDepthTolerance);
        const Real normalDot = Dot(hullResult.manifold.normal, analyticResult.manifold.normal);
        minimumSphereNormalDot = std::min(minimumSphereNormalDot, normalDot);
        check.AtLeast("hull-sphere normal aligns with analytic oracle", normalDot,
                      kGjkEpaNormalDotTolerance);
    }

    // Hull-cube vs hull-cube against an independent 15-axis box-box SAT oracle.
    const Vec3 otherHalfExtents{0.9F, 0.85F, 1.0F};
    const Shape3 otherHull = BoxHullShape(otherHalfExtents);
    const Shape3 otherBox = BoxShape(otherHalfExtents);
    for (int sample = 0; sample < kGjkEpaSamples; ++sample) {
        const Transform3 transformA = RandomPose(rng, Vec3{}, 1.5F);
        const Vec3 offset = RandomDirection(rng) * RangeReal(rng, 0.2F, 1.8F);
        const Transform3 transformB{RandomRotation(rng), transformA.Translation() + offset};
        const auto hullResult = CollideDetailed(hullBox, transformA, otherHull, transformB);
        const auto analyticResult = CollideDetailed(box, transformA, otherBox, transformB);
        const BoxSatOracle3 oracle =
            ComputeBoxBoxSatOracle3(boxHalfExtents, transformA, otherHalfExtents, transformB);
        const bool hullTouches = hullResult.manifold.IsTouching();
        const bool analyticTouches = analyticResult.manifold.IsTouching();
        check.True("hull-hull touch classification matches analytic box-box",
                   hullTouches == analyticTouches);
        check.True("analytic box-box classification matches SAT oracle",
                   analyticTouches == oracle.touching);
        check.True("hull-hull touch classification matches SAT oracle",
                   hullTouches == oracle.touching);
        if (!hullTouches || !oracle.touching) {
            continue;
        }
        check.True("hull-hull uses GJK/EPA path", hullResult.path == NarrowphasePath3::GjkEpa);
        check.True("hull-hull GJK iteration cap",
                   hullResult.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
        check.True("hull-hull EPA iteration cap",
                   hullResult.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        CheckManifold(check, hullResult.manifold, true);
        Real hullDepth = 0.0F;
        for (std::uint8_t i = 0U; i < hullResult.manifold.pointCount; ++i) {
            hullDepth = std::max(hullDepth, hullResult.manifold.points[i].penetration);
        }
        const Real depthError = std::fabs(hullDepth - oracle.minimumOverlap);
        maxBoxDepthError = std::max(maxBoxDepthError, depthError);
        check.True("hull-hull depth matches SAT oracle", depthError <= kGjkEpaDepthTolerance);
        // Accept any candidate axis whose overlap is within the depth tolerance:
        // near-tied SAT axes can flip within tolerance while depths still agree.
        Real normalDot = -1.0F;
        for (std::size_t candidate = 0U; candidate < oracle.candidateCount; ++candidate) {
            if (oracle.candidateOverlaps[candidate] <=
                oracle.minimumOverlap + kGjkEpaDepthTolerance) {
                normalDot = std::max(
                    normalDot, Dot(hullResult.manifold.normal, oracle.candidateNormals[candidate]));
            }
        }
        minimumBoxNormalDot = std::min(minimumBoxNormalDot, normalDot);
        check.AtLeast("hull-hull normal aligns with SAT oracle", normalDot,
                      kGjkEpaNormalDotTolerance);
    }

    // Non-box polytopes prove the generic GJK/EPA path for arbitrary hulls.
    const auto tetraOcta = CollideDetailed(TetraHullShape(1.1F), Transform3{}, OctaHullShape(1.0F),
                                           Transform3{Quat{}, Vec3{0.25F, 0.15F, 0.1F}});
    CheckManifold(check, tetraOcta.manifold, true);
    check.True("tetra-octa uses GJK/EPA path", tetraOcta.path == NarrowphasePath3::GjkEpa);
    check.True("tetra-octa finite positive depth",
               std::isfinite(tetraOcta.manifold.points[0].penetration) &&
                   tetraOcta.manifold.points[0].penetration > 0.0F);

    return ExpectChecker(
        check,
        "GJK/EPA matched analytic sphere-box and SAT box-box oracles (max sphere depth error " +
            std::to_string(maxSphereDepthError) + " m, max box depth error " +
            std::to_string(maxBoxDepthError) + " m, min normal dots " +
            std::to_string(minimumSphereNormalDot) + "/" + std::to_string(minimumBoxNormalDot) +
            ", seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 6: mass_properties_3d_match_formulas                                 */
/* -------------------------------------------------------------------------- */

CheckResult MassProperties3dMatchFormulas(const CheckContext& context) {
    Checker check;

    const Real sphereRadius = 1.3F;
    const Real sphereDensity = 2.2F;
    const auto sphere = ComputeMassProperties(SphereShape(sphereRadius), sphereDensity);
    check.True("sphere mass properties ok", sphere.Ok());
    const Real sphereMass =
        sphereDensity * (4.0F / 3.0F) * kPi * sphereRadius * sphereRadius * sphereRadius;
    check.NearValue("sphere mass", sphere.properties.mass, sphereMass,
                    kMassRelativeTolerance * sphereMass);
    const Real sphereInertia = 0.4F * sphereMass * sphereRadius * sphereRadius;
    const Real sphereInertiaTolerance = kMassRelativeTolerance * sphereInertia;
    check.NearValue("sphere inertia x", sphere.properties.inertia.columns[0].x, sphereInertia,
                    sphereInertiaTolerance);
    check.NearValue("sphere inertia y", sphere.properties.inertia.columns[1].y, sphereInertia,
                    sphereInertiaTolerance);
    check.NearValue("sphere inertia z", sphere.properties.inertia.columns[2].z, sphereInertia,
                    sphereInertiaTolerance);

    const Vec3 halfExtents{0.8F, 1.7F, 2.4F};
    const Real boxDensity = 1.6F;
    const auto box = ComputeMassProperties(BoxShape(halfExtents), boxDensity);
    check.True("box mass properties ok", box.Ok());
    const Real width = 2.0F * halfExtents.x;
    const Real height = 2.0F * halfExtents.y;
    const Real depth = 2.0F * halfExtents.z;
    const Real boxMass = boxDensity * width * height * depth;
    check.NearValue("box mass", box.properties.mass, boxMass, kMassRelativeTolerance * boxMass);
    check.NearValue("box inertia x", box.properties.inertia.columns[0].x,
                    boxMass * (height * height + depth * depth) / 12.0F,
                    kMassRelativeTolerance * boxMass);
    check.NearValue("box inertia y", box.properties.inertia.columns[1].y,
                    boxMass * (width * width + depth * depth) / 12.0F,
                    kMassRelativeTolerance * boxMass);
    check.NearValue("box inertia z", box.properties.inertia.columns[2].z,
                    boxMass * (width * width + height * height) / 12.0F,
                    kMassRelativeTolerance * boxMass);

    const Real capsuleRadius = 0.55F;
    const Real capsuleHalfHeight = 0.9F;
    const Real capsuleDensity = 2.8F;
    const auto capsule =
        ComputeMassProperties(CapsuleShape(capsuleRadius, capsuleHalfHeight), capsuleDensity);
    check.True("capsule mass properties ok", capsule.Ok());
    const Real r = capsuleRadius;
    const Real h = capsuleHalfHeight;
    const Real cylinderMass = capsuleDensity * kPi * r * r * (2.0F * h);
    const Real hemisphereMass = capsuleDensity * (2.0F / 3.0F) * kPi * r * r * r;
    const Real capsuleMass = cylinderMass + 2.0F * hemisphereMass;
    check.NearValue("capsule mass", capsule.properties.mass, capsuleMass,
                    kMassRelativeTolerance * capsuleMass);
    const Real cylinderInertiaY = 0.5F * cylinderMass * r * r;
    const Real cylinderInertiaX = cylinderMass * (3.0F * r * r + 4.0F * h * h) / 12.0F;
    const Real centroidOffset = 3.0F * r / 8.0F;
    const Real hemisphereInertiaPerpCenter = 0.4F * hemisphereMass * r * r;
    const Real hemisphereInertiaPerpCentroid =
        hemisphereInertiaPerpCenter - hemisphereMass * centroidOffset * centroidOffset;
    const Real capOffset = h + centroidOffset;
    const Real expectedCapsuleX =
        cylinderInertiaX +
        2.0F * (hemisphereInertiaPerpCentroid + hemisphereMass * capOffset * capOffset);
    const Real expectedCapsuleY = cylinderInertiaY + 0.8F * hemisphereMass * r * r;
    check.NearValue("capsule inertia x", capsule.properties.inertia.columns[0].x, expectedCapsuleX,
                    kMassRelativeTolerance * expectedCapsuleX);
    check.NearValue("capsule inertia y", capsule.properties.inertia.columns[1].y, expectedCapsuleY,
                    kMassRelativeTolerance * expectedCapsuleY);
    check.NearValue("capsule inertia z", capsule.properties.inertia.columns[2].z, expectedCapsuleX,
                    kMassRelativeTolerance * expectedCapsuleX);

    // Hull cube at an offset matches the equivalent box and reports its shifted COM.
    const Vec3 hullCenter{3.0F, -1.5F, 2.0F};
    std::vector<Vec3> points;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                points.push_back(hullCenter + Vec3{static_cast<Real>(sx) * halfExtents.x,
                                                   static_cast<Real>(sy) * halfExtents.y,
                                                   static_cast<Real>(sz) * halfExtents.z});
            }
        }
    }
    const auto hullShape = MakeConvexHull(points);
    check.True("hull build ok", hullShape.Ok());
    const auto hull = ComputeMassProperties(hullShape.shape, boxDensity);
    check.True("hull mass properties ok", hull.Ok());
    check.NearValue("hull mass matches box", hull.properties.mass, boxMass,
                    kMassRelativeTolerance * boxMass);
    check.NearVec("hull center of mass", hull.properties.centerOfMass, hullCenter, 2.0e-3F);
    check.NearValue("hull inertia x matches box", hull.properties.inertia.columns[0].x,
                    box.properties.inertia.columns[0].x,
                    kHullBoxInertiaTolerance * box.properties.inertia.columns[0].x);
    check.NearValue("hull inertia y matches box", hull.properties.inertia.columns[1].y,
                    box.properties.inertia.columns[1].y,
                    kHullBoxInertiaTolerance * box.properties.inertia.columns[1].y);
    check.NearValue("hull inertia z matches box", hull.properties.inertia.columns[2].z,
                    box.properties.inertia.columns[2].z,
                    kHullBoxInertiaTolerance * box.properties.inertia.columns[2].z);

    // Inverse inertia reconstructs identity for all shape classes.
    const MassProperties3* samples[] = {&sphere.properties, &box.properties, &capsule.properties,
                                        &hull.properties};
    for (const MassProperties3* properties : samples) {
        const Mat3 product = properties->inertia * properties->inverseInertia;
        const Mat3 identity = Mat3::Identity();
        for (std::size_t column = 0U; column < 3U; ++column) {
            check.NearVec("inertia * inverse inertia identity", product.columns[column],
                          identity.columns[column], 2.0e-3F);
        }
    }

    check.True("zero density rejected",
               ComputeMassProperties(SphereShape(1.0F), 0.0F).error == Shape3Error::InvalidDensity);
    check.True("negative density rejected", ComputeMassProperties(SphereShape(1.0F), -2.0F).error ==
                                                Shape3Error::InvalidDensity);
    check.True(
        "non-finite density rejected",
        ComputeMassProperties(SphereShape(1.0F), std::numeric_limits<Real>::quiet_NaN()).error ==
            Shape3Error::NonFiniteValue);

    return ExpectChecker(
        check, "sphere, box, capsule and convex hull mass/inertia matched analytic formulas "
               "(seed-independent check, context seed=" +
                   std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 7: pair_flip_symmetry_randomized_3d                                  */
/* -------------------------------------------------------------------------- */

CheckResult PairFlipSymmetryRandomized3d(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedFlip);
    const std::array<Shape3, 8> shapes{SphereShape(0.65F),
                                       SphereShape(0.9F),
                                       BoxShape(Vec3{0.8F, 0.55F, 0.7F}),
                                       BoxShape(Vec3{0.5F, 0.9F, 1.1F}),
                                       CapsuleShape(0.4F, 0.8F),
                                       CapsuleShape(0.3F, 1.2F),
                                       BoxHullShape(Vec3{0.75F, 0.6F, 0.85F}),
                                       OctaHullShape(0.95F)};

    int testedPairs = 0;
    int overlappingPairs = 0;
    int cappedPairs = 0;
    for (int sample = 0; sample < kFlipSamples; ++sample) {
        const std::size_t indexA =
            static_cast<std::size_t>(rng.NextBelow(static_cast<std::uint64_t>(shapes.size())));
        const std::size_t indexB =
            static_cast<std::size_t>(rng.NextBelow(static_cast<std::uint64_t>(shapes.size())));
        const Shape3& shapeA = shapes[indexA];
        const Shape3& shapeB = shapes[indexB];
        check.True("pool shape valid", IsValidShape3(shapeA) && IsValidShape3(shapeB));

        const Vec3 centerA{RangeReal(rng, -1.5F, 1.5F), RangeReal(rng, -1.5F, 1.5F),
                           RangeReal(rng, -1.5F, 1.5F)};
        const Vec3 offset = RandomDirection(rng) * RangeReal(rng, 0.0F, 1.9F);
        const Vec3 centerB = centerA + offset;
        const Transform3 transformA{RandomRotation(rng), centerA};
        const Transform3 transformB{RandomRotation(rng), centerB};

        const CollisionResult3 resultAB = CollideDetailed(shapeA, transformA, shapeB, transformB);
        const CollisionResult3 resultBA = CollideDetailed(shapeB, transformB, shapeA, transformA);
        CheckManifold(check, resultAB.manifold, resultAB.manifold.IsTouching());
        CheckManifold(check, resultBA.manifold, resultBA.manifold.IsTouching());
        check.True("flip touch classification matches",
                   resultAB.manifold.IsTouching() == resultBA.manifold.IsTouching());
        check.True("flip path matches", resultAB.path == resultBA.path);
        check.True("flip GJK iterations match", resultAB.gjkIterations == resultBA.gjkIterations);
        check.True("flip EPA iterations match", resultAB.epaIterations == resultBA.epaIterations);
        check.True("flip EPA cap flag matches",
                   resultAB.epaHitIterationCap == resultBA.epaHitIterationCap);
        check.True("GJK iteration cap",
                   resultAB.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
        check.True("EPA iteration cap",
                   resultAB.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        ++testedPairs;
        if (resultAB.epaHitIterationCap) {
            ++cappedPairs;
        }
        if (!resultAB.manifold.IsTouching()) {
            check.True("both empty manifolds", resultBA.manifold.pointCount == 0U);
            continue;
        }
        ++overlappingPairs;
        check.True("flip point count matches",
                   resultAB.manifold.pointCount == resultBA.manifold.pointCount);
        const Real normalDot = Dot(resultAB.manifold.normal, resultBA.manifold.normal);
        check.True("flip normal reverses",
                   normalDot <= kFlipNormalDotTolerance && normalDot >= -1.0F - 1.0e-4F);
        for (std::uint8_t i = 0U; i < resultAB.manifold.pointCount; ++i) {
            const ContactPoint3& pointAB = resultAB.manifold.points[i];
            const ContactPoint3& pointBA = resultBA.manifold.points[i];
            check.True("flip penetration preserved",
                       std::isfinite(pointAB.penetration) &&
                           std::fabs(pointAB.penetration - pointBA.penetration) <=
                               kFlipPenetrationTolerance);
            check.NearVec("flip contact position preserved", pointAB.position, pointBA.position,
                          kFlipPositionTolerance);
            check.True("flip feature id preserved", pointAB.featureId == pointBA.featureId);
            check.True("flip point remains finite",
                       IsFiniteVec(pointAB.position) && IsFiniteVec(pointBA.position));
        }
    }
    check.True("tested enough randomized pairs", testedPairs == kFlipSamples);
    check.True("enough overlapping pairs for flip coverage", overlappingPairs >= 50);

    return ExpectChecker(
        check, "A/B swap symmetry verified on " + std::to_string(overlappingPairs) + "/" +
                   std::to_string(testedPairs) +
                   " overlapping random pairs (normal reversed, depth and points "
                   "preserved, EPA-capped pairs " +
                   std::to_string(cappedPairs) + ", seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 8: broadphase3d_matches_bruteforce_oracle                            */
/* -------------------------------------------------------------------------- */

CheckResult Broadphase3dMatchesBruteforceOracle(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedBroadphase);

    std::vector<std::pair<std::uint32_t, AABB3>> proxies;
    proxies.reserve(static_cast<std::size_t>(kBroadphaseProxyCount));
    Broadphase3 broadphase;
    broadphase.Reserve(static_cast<std::size_t>(kBroadphaseProxyCount));

    for (int i = 0; i < kBroadphaseProxyCount; ++i) {
        const Vec3 center{RangeReal(rng, -12.0F, 12.0F), RangeReal(rng, -12.0F, 12.0F),
                          RangeReal(rng, -12.0F, 12.0F)};
        const Vec3 half{RangeReal(rng, 0.25F, 2.5F), RangeReal(rng, 0.25F, 2.5F),
                        RangeReal(rng, 0.25F, 2.5F)};
        const AABB3 aabb{center - half, center + half};
        const std::uint32_t id = static_cast<std::uint32_t>(i * 7 + (i % 3 == 0 ? 1000 : 3));
        check.True("add proxy unique id", broadphase.AddProxy(id, aabb));
        proxies.emplace_back(id, aabb);
    }
    check.True("proxy count matches", broadphase.ProxyCount() == proxies.size());

    const auto bruteForceOracle = [](const std::vector<std::pair<std::uint32_t, AABB3>>& list) {
        std::vector<PairKey> pairs;
        for (std::size_t i = 0U; i < list.size(); ++i) {
            for (std::size_t j = i + 1U; j < list.size(); ++j) {
                if (list[i].second.Overlaps(list[j].second)) {
                    const std::uint32_t a = list[i].first;
                    const std::uint32_t b = list[j].first;
                    pairs.push_back(PairKey{std::min(a, b), std::max(a, b)});
                }
            }
        }
        std::sort(pairs.begin(), pairs.end());
        return pairs;
    };

    std::vector<PairKey> pairs;
    broadphase.ComputePairs(pairs);
    const std::vector<PairKey> expected = bruteForceOracle(proxies);
    check.True("broadphase3d pair count matches brute force", pairs.size() == expected.size());
    check.True("broadphase3d pairs match brute force exactly", pairs == expected);
    check.True("broadphase3d pairs canonical and unique",
               std::adjacent_find(pairs.begin(), pairs.end()) == pairs.end());

    // Mutate: remove every fifth proxy, update every seventh remaining proxy.
    std::vector<std::pair<std::uint32_t, AABB3>> mutated;
    mutated.reserve(proxies.size());
    for (std::size_t i = 0U; i < proxies.size(); ++i) {
        if (i % 5U == 0U) {
            check.True("remove proxy", broadphase.RemoveProxy(proxies[i].first));
            continue;
        }
        std::pair<std::uint32_t, AABB3> entry = proxies[i];
        if (i % 7U == 0U) {
            const Vec3 center{RangeReal(rng, -8.0F, 8.0F), RangeReal(rng, -8.0F, 8.0F),
                              RangeReal(rng, -8.0F, 8.0F)};
            const Vec3 half{RangeReal(rng, 0.4F, 2.0F), RangeReal(rng, 0.4F, 2.0F),
                            RangeReal(rng, 0.4F, 2.0F)};
            entry.second = AABB3{center - half, center + half};
            check.True("update proxy", broadphase.UpdateProxy(entry.first, entry.second));
        }
        mutated.push_back(entry);
    }
    broadphase.ComputePairs(pairs);
    const std::vector<PairKey> expectedMutated = bruteForceOracle(mutated);
    check.True("mutated broadphase3d pair count matches brute force",
               pairs.size() == expectedMutated.size());
    check.True("mutated broadphase3d pairs match brute force exactly", pairs == expectedMutated);

    // Insert the same set in reverse order into a fresh structure: pair output is identical.
    Broadphase3 broadphaseReverse;
    broadphaseReverse.Reserve(mutated.size());
    for (auto it = mutated.rbegin(); it != mutated.rend(); ++it) {
        check.True("reverse add proxy", broadphaseReverse.AddProxy(it->first, it->second));
    }
    std::vector<PairKey> reversePairs;
    broadphaseReverse.ComputePairs(reversePairs);
    check.True("insertion order does not affect pair sequence", reversePairs == expectedMutated);

    return ExpectChecker(check, std::to_string(kBroadphaseProxyCount) +
                                    " proxies matched brute force (" +
                                    std::to_string(expected.size()) + " pairs before mutation, " +
                                    std::to_string(expectedMutated.size()) +
                                    " after mutation, seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 9: randomized_convex_pairs_no_nan                                    */
/* -------------------------------------------------------------------------- */

CheckResult RandomizedConvexPairsNoNan(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedNoNan);
    std::vector<Shape3> shapes;
    shapes.reserve(12U);
    shapes.push_back(SphereShape(0.6F));
    shapes.push_back(BoxShape(Vec3{0.7F, 0.5F, 0.9F}));
    shapes.push_back(CapsuleShape(0.35F, 0.8F));
    shapes.push_back(OctaHullShape(0.9F));
    shapes.push_back(TetraHullShape(1.0F));
    for (int i = 0; i < 7; ++i) {
        const Shape3 hull = RandomHullShape(rng, RangeReal(rng, 0.5F, 1.3F));
        check.True("random hull is valid", IsValidShape3(hull));
        shapes.push_back(hull);
    }

    int touchingCount = 0;
    int separatedCount = 0;
    for (int sample = 0; sample < kNoNanSamples; ++sample) {
        const Shape3& shapeA = shapes[static_cast<std::size_t>(
            rng.NextBelow(static_cast<std::uint64_t>(shapes.size())))];
        const Shape3& shapeB = shapes[static_cast<std::size_t>(
            rng.NextBelow(static_cast<std::uint64_t>(shapes.size())))];
        const Vec3 centerA{RangeReal(rng, -3.0F, 3.0F), RangeReal(rng, -3.0F, 3.0F),
                           RangeReal(rng, -3.0F, 3.0F)};
        // Include both deep overlaps and well-separated cases.
        const Real distanceScale = (sample % 4 == 0) ? 0.35F : 2.6F;
        const Vec3 centerB = centerA + RandomDirection(rng) * RangeReal(rng, 0.0F, distanceScale);
        const Transform3 transformA{RandomRotation(rng), centerA};
        const Transform3 transformB{RandomRotation(rng), centerB};

        const CollisionResult3 result = CollideDetailed(shapeA, transformA, shapeB, transformB);
        CheckManifold(check, result.manifold, result.manifold.IsTouching());
        check.True("path valid", result.path == NarrowphasePath3::None ||
                                     result.path == NarrowphasePath3::Analytic ||
                                     result.path == NarrowphasePath3::GjkEpa);
        check.True("GJK iterations bounded",
                   result.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
        check.True("EPA iterations bounded",
                   result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        if (result.manifold.IsTouching()) {
            ++touchingCount;
            check.True("touch path not none", result.path != NarrowphasePath3::None);
            check.NearValue("normal finite unit length", result.manifold.normal.Length(), 1.0F,
                            1.0e-3F);
        } else {
            ++separatedCount;
            check.True("separated path none", result.path == NarrowphasePath3::None);
        }

        const ContactManifold3 repeat = Collide(shapeA, transformA, shapeB, transformB);
        check.True("repeated collision deterministic",
                   repeat.pointCount == result.manifold.pointCount);
        if (repeat.pointCount > 0U) {
            check.True("repeat normal deterministic",
                       (repeat.normal - result.manifold.normal).LengthSquared() <= 1.0e-12F);
            for (std::uint8_t i = 0U; i < repeat.pointCount; ++i) {
                check.True("repeat point finite", IsFiniteVec(repeat.points[i].position) &&
                                                      std::isfinite(repeat.points[i].penetration));
                check.True("repeat point deterministic",
                           (repeat.points[i].position - result.manifold.points[i].position)
                                   .LengthSquared() <= 1.0e-12F);
            }
        }
    }
    check.True("randomized pairs produced contacts", touchingCount >= 60);
    check.True("randomized pairs produced separations", separatedCount >= 20);

    return ExpectChecker(
        check, std::to_string(kNoNanSamples) +
                   " randomized convex pairs (hulls/sphere/box/capsule) "
                   "had finite fields, bounded iterations and deterministic repeats (" +
                   std::to_string(touchingCount) + " touching, " + std::to_string(separatedCount) +
                   " separated, seed=" + std::to_string(context.seed) + ")");
}

/* -------------------------------------------------------------------------- */
/* Check 10: epa_deep_overlap_respects_iteration_cap                          */
/* -------------------------------------------------------------------------- */

CheckResult EpaDeepOverlapRespectsIterationCap(const CheckContext& context) {
    Checker check;
    DeterministicRng rng(context.seed ^ kSeedEpaCap);
    const Shape3 boxHull = BoxHullShape(Vec3{1.0F, 1.0F, 1.0F});
    const Shape3 octaHull = OctaHullShape(1.0F);
    const Shape3 tetraHull = TetraHullShape(1.0F);
    const Shape3 sphere = SphereShape(0.8F);
    const Shape3 capsule = CapsuleShape(0.5F, 0.8F);

    int samples = 0;
    int cappedSamples = 0;
    int maxGjkIterations = 0;
    int maxEpaIterations = 0;
    for (int sample = 0; sample < 60; ++sample) {
        const Shape3* shapeA = nullptr;
        const Shape3* shapeB = nullptr;
        switch (sample % 5) {
        case 0:
            shapeA = &boxHull;
            shapeB = &boxHull;
            break;
        case 1:
            shapeA = &octaHull;
            shapeB = &octaHull;
            break;
        case 2:
            shapeA = &tetraHull;
            shapeB = &boxHull;
            break;
        case 3:
            shapeA = &sphere;
            shapeB = &boxHull;
            break;
        default:
            shapeA = &capsule;
            shapeB = &octaHull;
            break;
        }
        const Vec3 center{RangeReal(rng, -0.4F, 0.4F), RangeReal(rng, -0.4F, 0.4F),
                          RangeReal(rng, -0.4F, 0.4F)};
        const Real angle = RangeReal(rng, -kPi, kPi);
        const Transform3 transformA{RandomRotation(rng), center};
        const Transform3 transformB{Quat::FromAxisAngle(RandomDirection(rng), angle),
                                    center + RandomDirection(rng) * 0.05F};
        // The sampled offsets stay deep inside because every shape contains a
        // ball of radius >= 0.35 around its center.
        const CollisionResult3 result = CollideDetailed(*shapeA, transformA, *shapeB, transformB);
        check.True("deep overlap touching", result.manifold.IsTouching());
        check.True("deep overlap uses GJK/EPA", result.path == NarrowphasePath3::GjkEpa);
        check.True("GJK iterations within cap",
                   result.gjkIterations <= static_cast<std::uint8_t>(kGjkMaxIterations));
        check.True("EPA iterations within cap",
                   result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        CheckManifold(check, result.manifold, true);
        const Real depth = result.manifold.points[0].penetration;
        check.True("deep overlap depth finite and substantial",
                   std::isfinite(depth) && depth > kDeepOverlapMinimumDepth);
        check.True("deep overlap normal finite and non-zero",
                   IsFiniteVec(result.manifold.normal) &&
                       result.manifold.normal.LengthSquared() > 0.99F);
        check.True("deep overlap contact finite", IsFiniteVec(result.manifold.points[0].position));
        if (result.epaHitIterationCap) {
            ++cappedSamples;
            check.True("capped EPA still reports bounded iterations",
                       result.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
        }
        maxGjkIterations = std::max(maxGjkIterations, static_cast<int>(result.gjkIterations));
        maxEpaIterations = std::max(maxEpaIterations, static_cast<int>(result.epaIterations));
        ++samples;
    }

    // Explicitly concentric hulls at the origin exercise the deepest possible overlap.
    const auto concentric = CollideDetailed(boxHull, Transform3{}, octaHull, Transform3{});
    CheckManifold(check, concentric.manifold, true);
    check.True("concentric hulls touching", concentric.manifold.IsTouching());
    check.True("concentric uses GJK/EPA", concentric.path == NarrowphasePath3::GjkEpa);
    check.True("concentric EPA iterations bounded",
               concentric.epaIterations <= static_cast<std::uint8_t>(kEpaMaxIterations));
    check.True("concentric depth finite",
               std::isfinite(concentric.manifold.points[0].penetration) &&
                   concentric.manifold.points[0].penetration > 0.0F);
    check.True("concentric normal non-zero", concentric.manifold.normal.LengthSquared() > 0.99F);

    return ExpectChecker(
        check,
        std::to_string(samples) +
            " deep-overlap convex pairs respected the GJK/EPA iteration caps and kept finite "
            "non-zero normals (max GJK iterations " +
            std::to_string(maxGjkIterations) + "/" + std::to_string(kGjkMaxIterations) +
            ", max EPA iterations " + std::to_string(maxEpaIterations) + "/" +
            std::to_string(kEpaMaxIterations) + ", cap reached " + std::to_string(cappedSamples) +
            " times, seed=" + std::to_string(context.seed) + ")");
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 07 check (3D math and convex collision)", std::cout,
                    std::cerr);
    harness.AddCheck("vec3_quat_transform3_roundtrip", &Vec3QuatTransform3RoundTrip);
    harness.AddCheck("sphere_sphere_analytic_contact", &SphereSphereAnalyticContact);
    harness.AddCheck("sphere_box_and_capsule_analytic_contacts",
                     &SphereBoxAndCapsuleAnalyticContacts);
    harness.AddCheck("box_box_face_contact_up_to_four_points", &BoxBoxFaceContactUpToFourPoints);
    harness.AddCheck("gjk_epa_matches_analytic_oracles", &GjkEpaMatchesAnalyticOracles);
    harness.AddCheck("mass_properties_3d_match_formulas", &MassProperties3dMatchFormulas);
    harness.AddCheck("pair_flip_symmetry_randomized_3d", &PairFlipSymmetryRandomized3d);
    harness.AddCheck("broadphase3d_matches_bruteforce_oracle",
                     &Broadphase3dMatchesBruteforceOracle);
    harness.AddCheck("randomized_convex_pairs_no_nan", &RandomizedConvexPairsNoNan);
    harness.AddCheck("epa_deep_overlap_respects_iteration_cap",
                     &EpaDeepOverlapRespectsIterationCap);
    return harness.RunCli(argc, argv);
}
