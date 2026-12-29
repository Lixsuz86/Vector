#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <vectors/collision/shapes.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/dynamics/material.hpp>
#include <vectors/math/aabb2.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/world.hpp>

#include "near.hpp"

namespace {

using vectors::AABB2;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyType;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::RayCastHit;
using vectors::Real;
using vectors::Rot2;
using vectors::Shape;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::tests::Near;

constexpr Real kDistanceTolerance = 1.0e-3F;
constexpr Real kPointTolerance = 1.0e-3F;
constexpr Real kNormalTolerance = 1.0e-3F;

Shape CircleShape(Real radius) {
    return MakeCircle(radius).shape;
}

Shape BoxShape(Real halfWidth, Real halfHeight) {
    return MakeBox(halfWidth, halfHeight).shape;
}

BodyDef StaticDef(const Shape& shape, const Vec2& position, Real angle = 0.0F) {
    BodyDef def{};
    def.type = BodyType::Static;
    def.shape = shape;
    def.transform = Transform2{Rot2::FromAngle(angle), position};
    def.density = 1.0F;
    return def;
}

RayCastHit SentinelHit() {
    RayCastHit sentinel{};
    sentinel.body = BodyId::FromParts(123U, 456U);
    sentinel.point = Vec2{-11.0F, 12.0F};
    sentinel.normal = Vec2{0.25F, -0.5F};
    sentinel.distance = -77.0F;
    return sentinel;
}

void RequireSentinelUnchanged(const RayCastHit& hit, const RayCastHit& sentinel) {
    REQUIRE(hit.body == sentinel.body);
    REQUIRE(Near(hit.point.x, sentinel.point.x, kPointTolerance));
    REQUIRE(Near(hit.point.y, sentinel.point.y, kPointTolerance));
    REQUIRE(Near(hit.normal.x, sentinel.normal.x, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, sentinel.normal.y, kNormalTolerance));
    REQUIRE(Near(hit.distance, sentinel.distance, kDistanceTolerance));
}

struct QueryScene {
    World world;
    BodyId circle{};
    BodyId box{};
    BodyId polygon{};
    BodyId duplicateCircle{};

    QueryScene() {
        (void)world.SetGravity(Vec2{0.0F, 0.0F});
        const Shape triangle =
            MakePolygon(std::vector<Vec2>{Vec2{-8.0F, 0.0F}, Vec2{-6.0F, 0.0F}, Vec2{-8.0F, 2.0F}})
                .shape;
        const auto addedCircle = world.AddBody(StaticDef(CircleShape(1.0F), Vec2{0.0F, 0.0F}));
        const auto addedBox = world.AddBody(StaticDef(BoxShape(1.0F, 1.0F), Vec2{5.0F, 0.0F}));
        const auto addedPolygon = world.AddBody(StaticDef(triangle, Vec2{0.0F, 0.0F}));
        const auto addedDuplicate = world.AddBody(StaticDef(CircleShape(1.0F), Vec2{0.0F, 0.0F}));
        circle = addedCircle.id;
        box = addedBox.id;
        polygon = addedPolygon.id;
        duplicateCircle = addedDuplicate.id;
    }
};

} // namespace

TEST_CASE("ray casts hit nearest circle, box and polygon with analytic geometry",
          "[dynamics][queries]") {
    QueryScene scene;
    World& world = scene.world;
    RayCastHit hit{};

    // Non-normalized direction: distance is still reported in meters.
    REQUIRE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{2.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.circle);
    REQUIRE(Near(hit.distance, 4.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, -1.0F, kPointTolerance));
    REQUIRE(Near(hit.point.y, 0.0F, kPointTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 0.0F, kNormalTolerance));

    // Equal hit distances favour the lower body slot.
    REQUIRE(scene.circle.Index() < scene.duplicateCircle.Index());
    REQUIRE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.circle);

    // Tangent circle hit.
    REQUIRE(world.RayCast(Vec2{-5.0F, 1.0F}, Vec2{1.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.circle);
    REQUIRE(Near(hit.distance, 5.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, 0.0F, kPointTolerance));
    REQUIRE(Near(hit.point.y, 1.0F, kPointTolerance));
    REQUIRE(Near(hit.normal.x, 0.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 1.0F, kNormalTolerance));

    // Box from above.
    REQUIRE(world.RayCast(Vec2{5.0F, 10.0F}, Vec2{0.0F, -1.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.box);
    REQUIRE(Near(hit.distance, 9.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, 5.0F, kPointTolerance));
    REQUIRE(Near(hit.point.y, 1.0F, kPointTolerance));
    REQUIRE(Near(hit.normal.x, 0.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 1.0F, kNormalTolerance));

    // Convex polygon hypotenuse hit.
    REQUIRE(world.RayCast(Vec2{-2.0F, 1.0F}, Vec2{-1.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.polygon);
    REQUIRE(Near(hit.distance, 5.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, -7.0F, kPointTolerance));
    REQUIRE(Near(hit.point.y, 1.0F, kPointTolerance));
    const Real diagonal = 0.70710678F;
    REQUIRE(Near(hit.normal.x, diagonal, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, diagonal, kNormalTolerance));

    // Starts inside or on the boundary: distance zero, normal opposes the ray.
    REQUIRE(world.RayCast(Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    REQUIRE(hit.body == scene.circle);
    REQUIRE(Near(hit.distance, 0.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, 0.0F, kPointTolerance));
    REQUIRE(Near(hit.point.y, 0.0F, kPointTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 0.0F, kNormalTolerance));

    REQUIRE(world.RayCast(Vec2{5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    REQUIRE(hit.body == scene.box);
    REQUIRE(Near(hit.distance, 0.0F, kDistanceTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));

    REQUIRE(world.RayCast(Vec2{-7.0F, 0.5F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    REQUIRE(hit.body == scene.polygon);
    REQUIRE(Near(hit.distance, 0.0F, kDistanceTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 0.0F, kNormalTolerance));

    // Boundary point is treated as inside.
    REQUIRE(world.RayCast(Vec2{-1.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    REQUIRE(hit.body == scene.circle);
    REQUIRE(Near(hit.distance, 0.0F, kDistanceTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));
}

TEST_CASE("ray casts miss and reject invalid input without mutating the hit",
          "[dynamics][queries]") {
    QueryScene scene;
    World& world = scene.world;
    const RayCastHit sentinel = SentinelHit();
    RayCastHit hit = sentinel;

    REQUIRE_FALSE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 3.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);

    REQUIRE_FALSE(world.RayCast(Vec2{-5.0F, -2.0F}, Vec2{-1.0F, 0.0F}, 20.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);

    REQUIRE_FALSE(world.RayCast(Vec2{0.0F, 3.0F}, Vec2{0.0F, 1.0F}, 20.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);

    // Exactly maxDistance is still a hit.
    REQUIRE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 4.0F, hit));
    REQUIRE(hit.body == scene.circle);
    REQUIRE(Near(hit.distance, 4.0F, kDistanceTolerance));

    hit = sentinel;
    REQUIRE_FALSE(world.RayCast(Vec2{0.0F, 0.0F}, Vec2{0.0F, 0.0F}, 5.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);
    REQUIRE_FALSE(world.RayCast(Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F}, -1.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);
    REQUIRE_FALSE(world.RayCast(Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F},
                                Vec2{1.0F, 0.0F}, 5.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);
    REQUIRE_FALSE(world.RayCast(Vec2{0.0F, 0.0F}, Vec2{std::numeric_limits<Real>::infinity(), 0.0F},
                                5.0F, hit));
    RequireSentinelUnchanged(hit, sentinel);
    REQUIRE_FALSE(world.RayCast(Vec2{0.0F, 0.0F}, Vec2{1.0F, 0.0F},
                                std::numeric_limits<Real>::quiet_NaN(), hit));
    RequireSentinelUnchanged(hit, sentinel);

    // Removed bodies disappear from ray casts.
    REQUIRE(world.RemoveBody(scene.circle));
    REQUIRE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 20.0F, hit));
    REQUIRE(hit.body == scene.duplicateCircle);
    REQUIRE(Near(hit.distance, 4.0F, kDistanceTolerance));
    REQUIRE(world.RemoveBody(scene.duplicateCircle));
    REQUIRE_FALSE(world.RayCast(Vec2{-5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
}

TEST_CASE("ray casts handle rotated boxes", "[dynamics][queries]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, 0.0F}));
    // The diamond faces have outward normals (+-s, +-s), s = sqrt(1/2).
    // Shoot from outside along the inward normal of the lower-right face.
    const Real s = 0.70710678F;
    const Vec2 faceCenter{5.0F + s, -s};
    const Vec2 outwardNormal{s, -s};
    const Vec2 rayOrigin = faceCenter + outwardNormal * 5.0F;
    const auto box =
        world.AddBody(StaticDef(BoxShape(1.0F, 1.0F), Vec2{5.0F, 0.0F}, 0.25F * vectors::kPi));
    REQUIRE(box.Ok());

    RayCastHit hit{};
    REQUIRE(world.RayCast(rayOrigin, Vec2{-s, s}, 20.0F, hit));
    REQUIRE(hit.body == box.id);
    REQUIRE(Near(hit.distance, 5.0F, kDistanceTolerance));
    REQUIRE(Near(hit.point.x, faceCenter.x, kPointTolerance));
    REQUIRE(Near(hit.point.y, faceCenter.y, kPointTolerance));
    REQUIRE(Near(hit.normal.x, outwardNormal.x, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, outwardNormal.y, kNormalTolerance));

    REQUIRE(world.RayCast(Vec2{5.0F, 0.0F}, Vec2{1.0F, 0.0F}, 5.0F, hit));
    REQUIRE(hit.body == box.id);
    REQUIRE(Near(hit.distance, 0.0F, kDistanceTolerance));
    REQUIRE(Near(hit.normal.x, -1.0F, kNormalTolerance));
    REQUIRE(Near(hit.normal.y, 0.0F, kNormalTolerance));
}

TEST_CASE("AABB region queries overlap inclusively and preserve body slot order",
          "[dynamics][queries]") {
    QueryScene scene;
    World& world = scene.world;

    const auto circleOnly = world.QueryAabb(AABB2{Vec2{-1.5F, -1.5F}, Vec2{1.5F, 1.5F}});
    REQUIRE(circleOnly.size() == 2U);
    REQUIRE(circleOnly[0] == scene.circle);
    REQUIRE(circleOnly[1] == scene.duplicateCircle);

    const auto touchingBoundary = world.QueryAabb(AABB2{Vec2{1.0F, 0.0F}, Vec2{2.0F, 0.5F}});
    REQUIRE(touchingBoundary.size() == 2U);
    REQUIRE(touchingBoundary[0] == scene.circle);
    REQUIRE(touchingBoundary[1] == scene.duplicateCircle);

    const auto justOutside = world.QueryAabb(AABB2{Vec2{1.001F, 0.0F}, Vec2{2.0F, 0.5F}});
    REQUIRE(justOutside.empty());

    const auto circleAndBox = world.QueryAabb(AABB2{Vec2{-1.0F, -1.0F}, Vec2{6.0F, 1.0F}});
    REQUIRE(circleAndBox.size() == 3U);
    REQUIRE(circleAndBox[0] == scene.circle);
    REQUIRE(circleAndBox[1] == scene.box);
    REQUIRE(circleAndBox[2] == scene.duplicateCircle);

    const auto all = world.QueryAabb(AABB2{Vec2{-9.0F, -3.0F}, Vec2{7.0F, 3.0F}});
    REQUIRE(all.size() == 4U);
    REQUIRE(all[0] == scene.circle);
    REQUIRE(all[1] == scene.box);
    REQUIRE(all[2] == scene.polygon);
    REQUIRE(all[3] == scene.duplicateCircle);

    const auto polygonRegion = world.QueryAabb(AABB2{Vec2{-8.0F, 0.0F}, Vec2{-6.0F, 2.0F}});
    REQUIRE(polygonRegion.size() == 1U);
    REQUIRE(polygonRegion[0] == scene.polygon);

    const auto empty = world.QueryAabb(AABB2{Vec2{20.0F, 20.0F}, Vec2{21.0F, 21.0F}});
    REQUIRE(empty.empty());
    REQUIRE(world.QueryAabb(AABB2{Vec2{2.0F, 2.0F}, Vec2{-2.0F, -2.0F}}).empty());
    REQUIRE(
        world.QueryAabb(AABB2{Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0F}, Vec2{1.0F, 1.0F}})
            .empty());
    REQUIRE(
        world.QueryAabb(AABB2{Vec2{0.0F, 0.0F}, Vec2{1.0F, std::numeric_limits<Real>::infinity()}})
            .empty());

    // Transform updates change the queried bounds and include static bodies.
    REQUIRE(world.SetTransform(scene.circle, Transform2{Rot2{}, Vec2{20.0F, 0.0F}}));
    const auto oldRegion = world.QueryAabb(AABB2{Vec2{-1.5F, -1.5F}, Vec2{1.5F, 1.5F}});
    REQUIRE(oldRegion.size() == 1U);
    REQUIRE(oldRegion[0] == scene.duplicateCircle);
    const auto moved = world.QueryAabb(AABB2{Vec2{19.0F, -1.0F}, Vec2{21.0F, 1.0F}});
    REQUIRE(moved.size() == 1U);
    REQUIRE(moved[0] == scene.circle);

    // Kinematic and sleeping dynamic bodies are included as active bodies.
    BodyDef kinematicDef = StaticDef(BoxShape(0.5F, 0.5F), Vec2{30.0F, 0.0F});
    kinematicDef.type = BodyType::Kinematic;
    const auto kinematic = world.AddBody(kinematicDef);
    BodyDef dynamicDef = StaticDef(BoxShape(0.5F, 0.5F), Vec2{-30.0F, 0.0F});
    dynamicDef.type = BodyType::Dynamic;
    const auto dynamicBody = world.AddBody(dynamicDef);
    REQUIRE(kinematic.Ok());
    REQUIRE(dynamicBody.Ok());
    REQUIRE(world.SetBodyAwake(dynamicBody.id, false));
    const auto kinematics = world.QueryAabb(AABB2{Vec2{29.0F, -1.0F}, Vec2{31.0F, 1.0F}});
    REQUIRE(kinematics.size() == 1U);
    REQUIRE(kinematics[0] == kinematic.id);
    const auto sleepers = world.QueryAabb(AABB2{Vec2{-31.0F, -1.0F}, Vec2{-29.0F, 1.0F}});
    REQUIRE(sleepers.size() == 1U);
    REQUIRE(sleepers[0] == dynamicBody.id);

    // Removed bodies are excluded.
    REQUIRE(world.RemoveBody(scene.box));
    const auto afterRemoval = world.QueryAabb(AABB2{Vec2{4.0F, -1.0F}, Vec2{6.0F, 1.0F}});
    REQUIRE(afterRemoval.empty());
}
