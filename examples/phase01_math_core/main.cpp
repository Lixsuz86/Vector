#include "check_harness.hpp"
#include "deterministic_rng.hpp"

#include "vectors/core/ids.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/rot2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace {

using vectors::AABB2;
using vectors::BodyId;
using vectors::BodyTag;
using vectors::Cross;
using vectors::Dot;
using vectors::HandlePool;
using vectors::IsNearlyEqual;
using vectors::kAngleTolerance;
using vectors::kHalfPi;
using vectors::kMathTolerance;
using vectors::kPi;
using vectors::kTwoPi;
using vectors::Real;
using vectors::Rot2;
using vectors::ShapeId;
using vectors::ShapeTag;
using vectors::Transform2;
using vectors::Vec2;
using vectors::WrapAngle;
using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;

static_assert(std::is_trivially_copyable_v<Vec2>, "Vec2 must be a value type");
static_assert(std::is_trivially_copyable_v<Rot2>, "Rot2 must be a value type");
static_assert(std::is_trivially_copyable_v<Transform2>, "Transform2 must be a value type");
static_assert(std::is_trivially_copyable_v<AABB2>, "AABB2 must be a value type");
static_assert(std::is_trivially_copyable_v<BodyId>, "BodyId must be a value type");
static_assert(std::is_trivially_copyable_v<ShapeId>, "ShapeId must be a value type");
static_assert(!std::is_same_v<BodyId, ShapeId>, "BodyId and ShapeId must be distinct types");

class Checker {
public:
    bool Near(std::string_view label, Real actual, Real expected, Real tolerance) {
        if (IsNearlyEqual(actual, expected, tolerance)) {
            return true;
        }
        if (failure_.empty()) {
            failure_ = std::string(label) + ": expected " + std::to_string(expected) + ", got " +
                       std::to_string(actual);
        }
        return false;
    }

    bool True(std::string_view label, bool condition) {
        if (condition) {
            return true;
        }
        if (failure_.empty()) {
            failure_ = std::string(label) + " evaluated false";
        }
        return false;
    }

    [[nodiscard]] bool Ok() const noexcept {
        return failure_.empty();
    }

    [[nodiscard]] const std::string& Failure() const noexcept {
        return failure_;
    }

private:
    std::string failure_;
};

CheckResult ExpectChecker(const Checker& checker, std::string detail) {
    if (!checker.Ok()) {
        return Fail(checker.Failure());
    }
    return Pass(std::move(detail));
}

CheckResult Vec2OperationsMatchAnalyticValues(const CheckContext&) {
    const Vec2 a{3.0F, 4.0F};
    const Vec2 b{-4.0F, 3.0F};

    Checker check;
    const Vec2 sum = a + b;
    check.Near("a+b x", sum.x, -1.0F, kMathTolerance);
    check.Near("a+b y", sum.y, 7.0F, kMathTolerance);

    const Vec2 difference = a - b;
    check.Near("a-b x", difference.x, 7.0F, kMathTolerance);
    check.Near("a-b y", difference.y, 1.0F, kMathTolerance);

    const Vec2 negated = -a;
    check.Near("-a x", negated.x, -3.0F, kMathTolerance);
    check.Near("-a y", negated.y, -4.0F, kMathTolerance);

    const Vec2 scaled = a * 2.0F;
    check.Near("a*2 x", scaled.x, 6.0F, kMathTolerance);
    check.Near("a*2 y", scaled.y, 8.0F, kMathTolerance);

    const Vec2 scaledLeft = 0.5F * a;
    check.Near("0.5*a x", scaledLeft.x, 1.5F, kMathTolerance);
    check.Near("0.5*a y", scaledLeft.y, 2.0F, kMathTolerance);

    const Vec2 divided = a / 2.0F;
    check.Near("a/2 x", divided.x, 1.5F, kMathTolerance);
    check.Near("a/2 y", divided.y, 2.0F, kMathTolerance);

    check.Near("dot(a, b)", Dot(a, b), 0.0F, kMathTolerance);
    check.Near("cross(a, b)", Cross(a, b), 25.0F, kMathTolerance);

    const Vec2 scalarCross = Cross(2.0F, a);
    check.Near("cross(2, a) x", scalarCross.x, -8.0F, kMathTolerance);
    check.Near("cross(2, a) y", scalarCross.y, 6.0F, kMathTolerance);

    const Vec2 vectorCross = Cross(a, 2.0F);
    check.Near("cross(a, 2) x", vectorCross.x, 8.0F, kMathTolerance);
    check.Near("cross(a, 2) y", vectorCross.y, -6.0F, kMathTolerance);

    check.Near("lengthSquared(a)", a.LengthSquared(), 25.0F, kMathTolerance);
    check.Near("length(a)", a.Length(), 5.0F, kMathTolerance);

    const Vec2 unit = a.NormalizedOrZero();
    check.Near("normalized x", unit.x, 0.6F, kMathTolerance);
    check.Near("normalized y", unit.y, 0.8F, kMathTolerance);

    const Vec2 zeroNormalized = Vec2{}.NormalizedOrZero();
    check.Near("zero normalized x", zeroNormalized.x, 0.0F, kMathTolerance);
    check.Near("zero normalized y", zeroNormalized.y, 0.0F, kMathTolerance);

    return ExpectChecker(check, "dot, cross, length and normalization match analytic values");
}

CheckResult Rot2AngleWrapAndInverse(const CheckContext&) {
    Checker check;

    struct WrapCase {
        Real input;
        Real expected;
    };
    const WrapCase wrapCases[] = {
        {0.0F, 0.0F},
        {0.5F, 0.5F},
        {-0.5F, -0.5F},
        {kHalfPi, kHalfPi},
        {-kHalfPi, -kHalfPi},
        {kPi, -kPi},
        {-kPi, -kPi},
        {kTwoPi, 0.0F},
        {-kTwoPi, 0.0F},
        {kPi + 0.25F, -kPi + 0.25F},
        {-kPi - 0.25F, kPi - 0.25F},
    };
    for (const WrapCase& testCase : wrapCases) {
        const Real wrapped = WrapAngle(testCase.input);
        check.True("wrapped angle >= -pi", wrapped >= -kPi);
        check.True("wrapped angle < pi", wrapped < kPi);
        check.Near("wrapped angle circle equivalence", WrapAngle(wrapped - testCase.expected), 0.0F,
                   kAngleTolerance);
    }

    const Real angleCases[] = {
        0.0F,    0.25F,       -0.25F,       kHalfPi, -kHalfPi, kPi,   -kPi,   kTwoPi,
        -kTwoPi, kPi + 0.25F, -kPi - 0.25F, 5.5F,    -5.5F,    31.0F, -31.0F,
    };
    const Vec2 probe{1.0F, 0.0F};
    for (const Real input : angleCases) {
        const Rot2 rotation = Rot2::FromAngle(input);
        const Real angle = rotation.Angle();
        check.True("Rot2 angle >= -pi", angle >= -kPi);
        check.True("Rot2 angle < pi", angle < kPi);
        check.Near("Rot2 angle circle equivalence", WrapAngle(angle - WrapAngle(input)), 0.0F,
                   kAngleTolerance);
        check.Near("Rot2 unit length",
                   rotation.Cos() * rotation.Cos() + rotation.Sin() * rotation.Sin(), 1.0F,
                   kMathTolerance);

        const Rot2 inverseComposed = rotation * rotation.Inverse();
        check.Near("Rot2 * inverse cos", inverseComposed.Cos(), 1.0F, kMathTolerance);
        check.Near("Rot2 * inverse sin", inverseComposed.Sin(), 0.0F, kMathTolerance);

        const Vec2 rotated = rotation * probe;
        const Vec2 roundTrip = rotation.Inverse() * rotated;
        check.Near("Rot2 inverse round trip x", roundTrip.x, probe.x, kMathTolerance);
        check.Near("Rot2 inverse round trip y", roundTrip.y, probe.y, kMathTolerance);
    }

    const Rot2 quarterTurn = Rot2::FromAngle(kHalfPi);
    const Vec2 quarterRotated = quarterTurn * Vec2{1.0F, 0.0F};
    check.Near("quarter turn x", quarterRotated.x, 0.0F, kMathTolerance);
    check.Near("quarter turn y", quarterRotated.y, 1.0F, kMathTolerance);
    check.Near("quarter turn cos", quarterTurn.Cos(), 0.0F, kMathTolerance);
    check.Near("quarter turn sin", quarterTurn.Sin(), 1.0F, kMathTolerance);

    return ExpectChecker(check, "angle wrapping covers +/-pi and rotations invert/unit-length");
}

CheckResult Transform2ComposeInverseRoundtrip(const CheckContext&) {
    Checker check;

    const Transform2 identity;
    const Vec2 identityPoint{3.0F, -4.0F};
    const Vec2 identityResult = identity.TransformPoint(identityPoint);
    check.Near("identity x", identityResult.x, identityPoint.x, kMathTolerance);
    check.Near("identity y", identityResult.y, identityPoint.y, kMathTolerance);

    const Transform2 quarterTurn{Rot2::FromAngle(kHalfPi), Vec2{2.0F, -3.0F}};
    const Vec2 quarterResult = quarterTurn.TransformPoint(Vec2{1.0F, 0.0F});
    check.Near("quarter transform x", quarterResult.x, 2.0F, kMathTolerance);
    check.Near("quarter transform y", quarterResult.y, -2.0F, kMathTolerance);
    const Vec2 quarterBack = quarterTurn.InverseTransformPoint(quarterResult);
    check.Near("quarter inverse x", quarterBack.x, 1.0F, kMathTolerance);
    check.Near("quarter inverse y", quarterBack.y, 0.0F, kMathTolerance);

    const Transform2 a{Rot2::FromAngle(0.6F), Vec2{2.0F, -1.0F}};
    const Transform2 b{Rot2::FromAngle(-1.1F), Vec2{-0.5F, 3.0F}};
    const Transform2 c{Rot2::FromAngle(2.4F), Vec2{1.25F, 0.75F}};
    const Vec2 point{1.3F, -2.2F};

    const Vec2 leftAssociated = (a * b) * point;
    const Vec2 rightAssociated = a * (b * point);
    check.Near("composition associativity x", leftAssociated.x, rightAssociated.x, kMathTolerance);
    check.Near("composition associativity y", leftAssociated.y, rightAssociated.y, kMathTolerance);

    const Vec2 abcLeft = ((a * b) * c) * point;
    const Vec2 abcRight = (a * (b * c)) * point;
    check.Near("three-way associativity x", abcLeft.x, abcRight.x, kMathTolerance);
    check.Near("three-way associativity y", abcLeft.y, abcRight.y, kMathTolerance);

    const Vec2 composed = (a * b) * point;
    const Vec2 stepwise = a.TransformPoint(b.TransformPoint(point));
    check.Near("composed stepwise x", composed.x, stepwise.x, kMathTolerance);
    check.Near("composed stepwise y", composed.y, stepwise.y, kMathTolerance);

    const Vec2 inverseApplied = a.Inverse() * a.TransformPoint(point);
    check.Near("inverse * transform x", inverseApplied.x, point.x, kMathTolerance);
    check.Near("inverse * transform y", inverseApplied.y, point.y, kMathTolerance);

    const Vec2 forwardApplied = a * a.InverseTransformPoint(point);
    check.Near("transform * inverse x", forwardApplied.x, point.x, kMathTolerance);
    check.Near("transform * inverse y", forwardApplied.y, point.y, kMathTolerance);

    const Transform2 productInverse = a * a.Inverse();
    check.Near("transform product inverse cos", productInverse.Rotation().Cos(), 1.0F,
               kMathTolerance);
    check.Near("transform product inverse sin", productInverse.Rotation().Sin(), 0.0F,
               kMathTolerance);
    check.Near("transform product inverse tx", productInverse.Translation().x, 0.0F,
               kMathTolerance);
    check.Near("transform product inverse ty", productInverse.Translation().y, 0.0F,
               kMathTolerance);

    return ExpectChecker(check, "composition, inverse and point transform round trips agree");
}

CheckResult Aabb2OverlapMergeContains(const CheckContext&) {
    Checker check;
    const AABB2 a{Vec2{-1.0F, -2.0F}, Vec2{3.0F, 4.0F}};
    const AABB2 b{Vec2{2.0F, 1.0F}, Vec2{5.0F, 6.0F}};
    const AABB2 touching{Vec2{3.0F, -1.0F}, Vec2{5.0F, 1.0F}};
    const AABB2 separatedX{Vec2{3.5F, 0.0F}, Vec2{5.0F, 1.0F}};
    const AABB2 separatedY{Vec2{0.0F, 4.5F}, Vec2{1.0F, 5.0F}};

    check.True("overlap", a.Overlaps(b));
    check.True("overlap symmetric", b.Overlaps(a));
    check.True("touching overlap", a.Overlaps(touching));
    check.True("touching overlap symmetric", touching.Overlaps(a));
    check.True("separated x does not overlap", !a.Overlaps(separatedX));
    check.True("separated y does not overlap", !a.Overlaps(separatedY));

    const AABB2 merged = a.Merged(b);
    check.Near("merged min x", merged.min.x, -1.0F, kMathTolerance);
    check.Near("merged min y", merged.min.y, -2.0F, kMathTolerance);
    check.Near("merged max x", merged.max.x, 5.0F, kMathTolerance);
    check.Near("merged max y", merged.max.y, 6.0F, kMathTolerance);
    check.True("merged contains a", merged.Contains(a));
    check.True("merged contains b", merged.Contains(b));

    check.True("contains interior", a.Contains(Vec2{0.0F, 0.0F}));
    check.True("contains corner", a.Contains(Vec2{-1.0F, 4.0F}));
    check.True("rejects outside x", !a.Contains(Vec2{3.1F, 0.0F}));
    check.True("rejects outside y", !a.Contains(Vec2{0.0F, -2.1F}));
    check.True("contains inner box", a.Contains(AABB2{Vec2{0.0F, 0.0F}, Vec2{2.0F, 2.0F}}));
    check.True("rejects crossing box", !a.Contains(b));
    check.True("inner does not contain outer",
               !AABB2{Vec2{0.0F, 0.0F}, Vec2{2.0F, 2.0F}}.Contains(a));

    return ExpectChecker(check, "overlap, merge and contains agree with inclusive interval rules");
}

CheckResult HandleGenerationRejectsStaleAfterSlotReuse(const CheckContext&) {
    Checker check;

    const BodyId invalid;
    check.True("default handle is invalid", !invalid.IsValid());

    HandlePool<BodyTag> pool;
    pool.Reserve(4U);
    check.True("pool rejects empty handle", !pool.IsAlive(invalid));
    check.True("pool rejects releasing empty handle", !pool.Release(invalid));

    const BodyId first = pool.Acquire();
    check.True("first handle valid", first.IsValid());
    check.True("first handle alive", pool.IsAlive(first));
    check.True("one slot allocated", pool.SlotCount() == 1U);

    const std::uint32_t firstIndex = first.Index();
    const std::uint32_t firstGeneration = first.Generation();

    check.True("release first succeeds", pool.Release(first));
    check.True("released handle not alive", !pool.IsAlive(first));
    check.True("slot count unchanged after release", pool.SlotCount() == 1U);

    const BodyId second = pool.Acquire();
    check.True("second handle valid", second.IsValid());
    check.True("second handle alive", pool.IsAlive(second));
    check.True("slot reused at same index", second.Index() == firstIndex);
    check.True("generation changed on reuse", second.Generation() != firstGeneration);
    check.True("slot count still one", pool.SlotCount() == 1U);
    check.True("stale handle not alive", !pool.IsAlive(first));
    check.True("stale release rejected", !pool.Release(first));
    check.True("stale release did not kill live handle", pool.IsAlive(second));

    const BodyId staleSecond = second;
    check.True("release second succeeds", pool.Release(second));
    const BodyId third = pool.Acquire();
    check.True("third reuses same slot", third.Index() == firstIndex);
    check.True("third generation differs", third.Generation() != staleSecond.Generation());
    check.True("third handle alive", pool.IsAlive(third));
    check.True("second stale handle not alive", !pool.IsAlive(staleSecond));
    check.True("second stale release rejected", !pool.Release(staleSecond));
    check.True("third handle survived stale release", pool.IsAlive(third));

    HandlePool<ShapeTag> shapes;
    const ShapeId shape = shapes.Acquire();
    check.True("shape handle valid", shape.IsValid());
    check.True("shape handle alive in its own pool", shapes.IsAlive(shape));

    return ExpectChecker(check, "slot reuse increments generation and rejects stale handles");
}

CheckResult SeededRngKnownSequenceReproducible(const CheckContext& context) {
    Checker check;

    // Reference vector for SplitMix64 seeded with 0.
    const std::array<std::uint64_t, 5> expected = {
        0xE220A8397B1DCDAFULL, 0x6E789E6AA1B965F4ULL, 0x06C45D188009454FULL,
        0xF88BB8A8724C81ECULL, 0x1B39896A51A8749BULL,
    };
    DeterministicRng known(0U);
    for (std::size_t i = 0; i < expected.size(); ++i) {
        check.True("SplitMix64 seed-0 reference at index " + std::to_string(i),
                   known.NextU64() == expected[i]);
    }

    DeterministicRng first(context.seed);
    DeterministicRng second(context.seed);
    for (int i = 0; i < 32; ++i) {
        check.True("same seed reproduces NextU64 at step " + std::to_string(i),
                   first.NextU64() == second.NextU64());
    }

    DeterministicRng boundedFirst(context.seed);
    DeterministicRng boundedSecond(context.seed);
    for (int i = 0; i < 32; ++i) {
        const std::uint64_t firstValue = boundedFirst.NextBelow(1000U);
        const std::uint64_t secondValue = boundedSecond.NextBelow(1000U);
        check.True("same seed reproduces NextBelow at step " + std::to_string(i),
                   firstValue == secondValue);
        check.True("NextBelow stays below bound", firstValue < 1000U);
    }

    // A fresh pair of generators with the CLI seed must replay the same sequence.
    DeterministicRng replayA(context.seed);
    DeterministicRng replayB(context.seed);
    for (int i = 0; i < 16; ++i) {
        check.True("replay reproduces sequence at step " + std::to_string(i),
                   replayA.NextU64() == replayB.NextU64());
    }
    check.True("NextBelow(0) returns 0", replayA.NextBelow(0U) == 0U);

    DeterministicRng different(context.seed ^ 0x9E3779B97F4A7C15ULL);
    DeterministicRng baseline(context.seed);
    bool differs = false;
    for (int i = 0; i < 8; ++i) {
        if (different.NextU64() != baseline.NextU64()) {
            differs = true;
        }
    }
    check.True("different seed produces a different sequence", differs);

    DeterministicRng unitGenerator(context.seed);
    for (int i = 0; i < 16; ++i) {
        const double value = unitGenerator.NextUnitDouble();
        check.True("NextUnitDouble stays in [0, 1)", value >= 0.0 && value < 1.0);
    }

    return ExpectChecker(check, "SplitMix64 reference vector and seed=" +
                                    std::to_string(context.seed) + " replay verified");
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 01 check (math core)", std::cout, std::cerr);
    harness.AddCheck("vec2_operations_match_analytic_values", &Vec2OperationsMatchAnalyticValues);
    harness.AddCheck("rot2_angle_wrap_and_inverse", &Rot2AngleWrapAndInverse);
    harness.AddCheck("transform2_compose_inverse_roundtrip", &Transform2ComposeInverseRoundtrip);
    harness.AddCheck("aabb2_overlap_merge_contains", &Aabb2OverlapMergeContains);
    harness.AddCheck("handle_generation_rejects_stale_after_slot_reuse",
                     &HandleGenerationRejectsStaleAfterSlotReuse);
    harness.AddCheck("seeded_rng_known_sequence_reproducible", &SeededRngKnownSequenceReproducible);
    return harness.RunCli(argc, argv);
}
