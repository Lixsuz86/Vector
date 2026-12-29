#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <vector>

#include <vectors/collision/shapes.hpp>
#include <vectors/constraints/joints.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/debug_draw.hpp>
#include <vectors/world/world.hpp>

#include "near.hpp"

namespace {

using vectors::Body;
using vectors::BodyDef;
using vectors::BodyId;
using vectors::BodyResult;
using vectors::BodyType;
using vectors::DebugColor;
using vectors::DebugDraw;
using vectors::DebugDrawOptions;
using vectors::DistanceJointDef;
using vectors::kDebugColorAabb;
using vectors::kDebugColorCenterOfMass;
using vectors::kDebugColorContactNormal;
using vectors::kDebugColorContactPoint;
using vectors::kDebugColorJoint;
using vectors::kDebugColorJointAnchor;
using vectors::kDebugColorShapeDynamic;
using vectors::kDebugColorShapeSleeping;
using vectors::kDebugColorShapeStatic;
using vectors::kDebugColorVelocity;
using vectors::MakeBox;
using vectors::MakeCircle;
using vectors::MakePolygon;
using vectors::Real;
using vectors::Rot2;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::tests::Near;

constexpr Real kDt = 1.0F / 60.0F;
constexpr Real kMarkerTolerance = 1.0e-5F;

bool SameReal(Real a, Real b) {
    return std::bit_cast<std::uint32_t>(a) == std::bit_cast<std::uint32_t>(b);
}

struct LineRecord {
    Vec2 from{};
    Vec2 to{};
    DebugColor color = 0U;

    friend bool operator==(const LineRecord& a, const LineRecord& b) {
        return SameReal(a.from.x, b.from.x) && SameReal(a.from.y, b.from.y) &&
               SameReal(a.to.x, b.to.x) && SameReal(a.to.y, b.to.y) && a.color == b.color;
    }
};

struct PointRecord {
    Vec2 position{};
    Real size = 0.0F;
    DebugColor color = 0U;

    friend bool operator==(const PointRecord& a, const PointRecord& b) {
        return SameReal(a.position.x, b.position.x) && SameReal(a.position.y, b.position.y) &&
               SameReal(a.size, b.size) && a.color == b.color;
    }
};

struct Capture {
    std::vector<LineRecord> lines;
    std::vector<PointRecord> points;
};

void RecordLine(void* userData, const Vec2& from, const Vec2& to, DebugColor color) {
    auto* capture = static_cast<Capture*>(userData);
    capture->lines.push_back(LineRecord{from, to, color});
}

void RecordPoint(void* userData, const Vec2& position, Real size, DebugColor color) {
    auto* capture = static_cast<Capture*>(userData);
    capture->points.push_back(PointRecord{position, size, color});
}

DebugDraw MakeDraw(Capture& capture) {
    DebugDraw draw{};
    draw.userData = &capture;
    draw.line = &RecordLine;
    draw.point = &RecordPoint;
    return draw;
}

TEST_CASE("DrawDebug is a no-op with missing callbacks", "[world][debug]") {
    World world;
    BodyDef bodyDef{};
    bodyDef.type = BodyType::Dynamic;
    bodyDef.shape = MakeBox(0.5F, 0.5F).shape;
    bodyDef.density = 1.0F;
    const BodyResult box = world.AddBody(bodyDef);
    REQUIRE(box.Ok());
    const DebugDraw empty{};
    world.DrawDebug(empty);
    Capture lineCapture;
    DebugDraw onlyLine{};
    onlyLine.userData = &lineCapture;
    onlyLine.line = &RecordLine;
    DebugDrawOptions options{};
    options.aabbs = true;
    options.velocities = true;
    options.contacts = true;
    options.joints = true;
    options.centerOfMass = true;
    world.DrawDebug(onlyLine, options);
    REQUIRE(!lineCapture.lines.empty());
    REQUIRE(lineCapture.points.empty());
    Capture pointCapture;
    DebugDraw onlyPoint{};
    onlyPoint.userData = &pointCapture;
    onlyPoint.point = &RecordPoint;
    world.DrawDebug(onlyPoint, options);
    REQUIRE(!pointCapture.points.empty());
}

TEST_CASE("DrawDebug emits deterministic shape outlines in slot order", "[world][debug]") {
    World world;
    BodyDef floorDef{};
    floorDef.type = BodyType::Static;
    floorDef.shape = MakeBox(5.0F, 0.5F).shape;
    floorDef.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
    floorDef.density = 1.0F;
    const BodyResult floor = world.AddBody(floorDef);
    REQUIRE(floor.Ok());

    BodyDef boxDef{};
    boxDef.type = BodyType::Dynamic;
    boxDef.shape = MakeBox(0.5F, 0.5F).shape;
    boxDef.transform = Transform2{Rot2::FromAngle(0.3F), Vec2{0.0F, 2.0F}};
    boxDef.density = 1.0F;
    const BodyResult box = world.AddBody(boxDef);
    REQUIRE(box.Ok());

    BodyDef circleDef{};
    circleDef.type = BodyType::Dynamic;
    circleDef.shape = MakeCircle(0.4F).shape;
    circleDef.transform = Transform2{Rot2{}, Vec2{2.0F, 2.0F}};
    circleDef.density = 1.0F;
    const BodyResult circle = world.AddBody(circleDef);
    REQUIRE(circle.Ok());

    const Vec2 triangleVertices[3] = {Vec2{-0.4F, -0.3F}, Vec2{0.4F, -0.3F}, Vec2{0.0F, 0.4F}};
    BodyDef polygonDef{};
    polygonDef.type = BodyType::Static;
    polygonDef.shape = MakePolygon(triangleVertices).shape;
    polygonDef.transform = Transform2{Rot2{}, Vec2{-3.0F, 1.5F}};
    polygonDef.density = 1.0F;
    const BodyResult polygon = world.AddBody(polygonDef);
    REQUIRE(polygon.Ok());

    Capture first;
    DebugDrawOptions options{};
    options.shapes = true;
    options.aabbs = false;
    options.contacts = false;
    options.joints = false;
    options.velocities = false;
    options.centerOfMass = false;
    options.circleSegments = 12U;
    world.DrawDebug(MakeDraw(first), options);
    REQUIRE(first.lines.size() == 4U + 4U + 12U + 3U);
    REQUIRE(first.points.empty());
    for (const LineRecord& line : first.lines) {
        REQUIRE(std::isfinite(line.from.x));
        REQUIRE(std::isfinite(line.from.y));
        REQUIRE(std::isfinite(line.to.x));
        REQUIRE(std::isfinite(line.to.y));
    }
    for (std::size_t i = 0U; i < 4U; ++i) {
        REQUIRE(first.lines[i].color == kDebugColorShapeStatic);
        REQUIRE(first.lines[4U + i].color == kDebugColorShapeDynamic);
    }
    REQUIRE(first.lines[8U].color == kDebugColorShapeDynamic);
    REQUIRE(first.lines[20U].color == kDebugColorShapeStatic);

    // Circle vertices lie on the circle of radius 0.4 centered at (2, 2).
    constexpr Real kCircleTolerance = 1.0e-3F;
    for (std::size_t i = 8U; i < 20U; ++i) {
        const Vec2 delta = first.lines[i].from - Vec2{2.0F, 2.0F};
        REQUIRE(std::fabs(delta.Length() - 0.4F) < kCircleTolerance);
    }
    // Box corners rotate with the transform.
    const Vec2 expectedCorner = boxDef.transform.TransformPoint(Vec2{-0.5F, -0.5F});
    REQUIRE(std::fabs(first.lines[4U].from.x - expectedCorner.x) < kCircleTolerance);
    REQUIRE(std::fabs(first.lines[4U].from.y - expectedCorner.y) < kCircleTolerance);

    Capture second;
    world.DrawDebug(MakeDraw(second), options);
    REQUIRE(second.lines == first.lines);
    REQUIRE(second.points == first.points);

    Capture emptyCallbacks;
    DebugDraw draw{};
    draw.userData = &emptyCallbacks;
    world.DrawDebug(draw, options);
    REQUIRE(emptyCallbacks.lines.empty());
    REQUIRE(emptyCallbacks.points.empty());
}

TEST_CASE("DrawDebug colors sleeping bodies only when sleepState is enabled", "[world][debug]") {
    World world;
    BodyDef bodyDef{};
    bodyDef.type = BodyType::Dynamic;
    bodyDef.shape = MakeBox(0.5F, 0.5F).shape;
    bodyDef.density = 1.0F;
    const BodyResult body = world.AddBody(bodyDef);
    REQUIRE(body.Ok());
    REQUIRE(world.SetBodyAwake(body.id, false));

    DebugDrawOptions options{};
    options.circleSegments = 8U;
    Capture asleep;
    world.DrawDebug(MakeDraw(asleep), options);
    REQUIRE(asleep.lines.size() == 4U);
    REQUIRE(asleep.lines[0].color == kDebugColorShapeSleeping);

    options.sleepState = false;
    Capture noSleepColor;
    world.DrawDebug(MakeDraw(noSleepColor), options);
    REQUIRE(noSleepColor.lines.size() == 4U);
    REQUIRE(noSleepColor.lines[0].color == kDebugColorShapeDynamic);
}

TEST_CASE("DrawDebug emits AABBs, joints, velocities and center of mass", "[world][debug]") {
    World world;
    BodyDef anchorDef{};
    anchorDef.type = BodyType::Static;
    anchorDef.shape = MakeBox(0.25F, 0.25F).shape;
    anchorDef.transform = Transform2{Rot2{}, Vec2{0.0F, 4.0F}};
    anchorDef.density = 1.0F;
    const BodyResult anchor = world.AddBody(anchorDef);
    REQUIRE(anchor.Ok());

    BodyDef bobDef{};
    bobDef.type = BodyType::Dynamic;
    bobDef.shape = MakeBox(0.5F, 0.5F).shape;
    bobDef.transform = Transform2{Rot2{}, Vec2{0.0F, 2.0F}};
    bobDef.density = 1.0F;
    bobDef.linearVelocity = Vec2{3.0F, -1.0F};
    const BodyResult bob = world.AddBody(bobDef);
    REQUIRE(bob.Ok());

    DistanceJointDef joint{};
    joint.bodyA = anchor.id;
    joint.bodyB = bob.id;
    joint.length = 2.0F;
    REQUIRE(world.AddDistanceJoint(joint).Ok());

    DebugDrawOptions options{};
    options.shapes = false;
    options.aabbs = true;
    options.contacts = false;
    options.joints = true;
    options.velocities = true;
    options.centerOfMass = true;
    options.velocityScale = 0.5F;
    options.markerSize = 0.1F;

    Capture capture;
    world.DrawDebug(MakeDraw(capture), options);
    REQUIRE(capture.lines.size() == 4U + 4U + 1U + 1U);
    REQUIRE(capture.points.size() == 2U + 2U);
    for (std::size_t i = 0U; i < 8U; ++i) {
        REQUIRE(capture.lines[i].color == kDebugColorAabb);
    }
    REQUIRE(capture.lines[8U].color == kDebugColorVelocity);
    REQUIRE(capture.lines[9U].color == kDebugColorJoint);
    REQUIRE(Near(capture.lines[8U].from.x, bobDef.transform.Translation().x, kMarkerTolerance));
    REQUIRE(Near(capture.lines[8U].to.x, 3.0F * 0.5F, kMarkerTolerance));
    REQUIRE(Near(capture.lines[8U].to.y, 2.0F - 1.0F * 0.5F, kMarkerTolerance));

    REQUIRE(capture.points[0U].color == kDebugColorCenterOfMass);
    REQUIRE(capture.points[1U].color == kDebugColorCenterOfMass);
    REQUIRE(capture.points[2U].color == kDebugColorJointAnchor);
    REQUIRE(capture.points[3U].color == kDebugColorJointAnchor);
    REQUIRE(Near(capture.points[0U].size, 0.1F, kMarkerTolerance));
}

TEST_CASE("DrawDebug emits contact points and normals from the last step", "[world][debug]") {
    World world;
    REQUIRE(world.SetGravity(Vec2{0.0F, -9.81F}));
    BodyDef floorDef{};
    floorDef.type = BodyType::Static;
    floorDef.shape = MakeBox(4.0F, 0.5F).shape;
    floorDef.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
    floorDef.density = 1.0F;
    REQUIRE(world.AddBody(floorDef).Ok());
    BodyDef boxDef{};
    boxDef.type = BodyType::Dynamic;
    boxDef.shape = MakeBox(0.5F, 0.5F).shape;
    boxDef.transform = Transform2{Rot2{}, Vec2{0.0F, 0.9F}};
    boxDef.density = 1.0F;
    REQUIRE(world.AddBody(boxDef).Ok());
    for (int step = 0; step < 30; ++step) {
        REQUIRE(world.Step(kDt));
    }
    const auto contacts = world.Contacts();
    std::size_t contactPointCount = 0U;
    for (const auto& contact : contacts) {
        contactPointCount += contact.manifold.pointCount;
    }
    REQUIRE(contactPointCount > 0U);

    DebugDrawOptions options{};
    options.shapes = false;
    options.aabbs = false;
    options.contacts = true;
    options.contactNormals = true;
    options.joints = false;
    options.velocities = false;
    options.centerOfMass = false;
    options.contactNormalLength = 0.4F;
    options.markerSize = 0.05F;

    Capture capture;
    world.DrawDebug(MakeDraw(capture), options);
    REQUIRE(capture.points.size() == contactPointCount);
    REQUIRE(capture.lines.size() == contactPointCount);
    for (const PointRecord& point : capture.points) {
        REQUIRE(point.color == kDebugColorContactPoint);
        REQUIRE(Near(point.size, 0.05F, kMarkerTolerance));
    }
    for (const LineRecord& line : capture.lines) {
        REQUIRE(line.color == kDebugColorContactNormal);
    }
}

} // namespace
