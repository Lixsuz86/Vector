#pragma once

#include "vectors/collision/shapes.hpp"
#include "vectors/collision/shapes3d.hpp"
#include "vectors/dynamics/body.hpp"
#include "vectors/dynamics/body3.hpp"
#include "vectors/dynamics/material.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec2.hpp"
#include "vectors/math/vec3.hpp"
#include "vectors/world/world.hpp"
#include "vectors/world/world3.hpp"

#include <algorithm>
#include <cstddef>

namespace vectors::examples {

struct DenseGridOptions {
    int columns = 50;
    int rows = 20;
    Real spacing = 0.95F;
    Real halfExtent = 0.45F;
    Real firstCenterY = 1.0F;
    Real floorTopY = 0.0F;
    Real friction = 0.5F;
    Real restitution = 0.0F;
    Real density = 1.0F;
};

/// Fills an empty world with a contact-heavy grid of dynamic boxes on a static
/// floor bounded by two static walls. The layout is fully deterministic and
/// depends only on the options. Returns false when the world already has
/// bodies or when any generated body is rejected.
[[nodiscard]] inline bool BuildDenseBoxGrid2D(World& world, const DenseGridOptions& options) {
    if (world.BodyCount() != 0U || options.columns <= 0 || options.rows <= 0 ||
        options.halfExtent <= 0.0F || options.spacing <= 2.0F * options.halfExtent ||
        options.firstCenterY <= options.floorTopY + options.halfExtent) {
        return false;
    }
    if (!world.SetGravity(Vec2{0.0F, -9.81F})) {
        return false;
    }
    Material material{};
    material.friction = options.friction;
    material.restitution = options.restitution;

    const Real halfWidth =
        static_cast<Real>(options.columns) * options.spacing * 0.5F + options.spacing;
    const Real stackHeight = options.firstCenterY +
                             static_cast<Real>(options.rows - 1) * options.spacing +
                             options.halfExtent;
    const Real floorCenterY = options.floorTopY - 0.5F;
    const Real wallCenterX = halfWidth + 0.5F;
    const Real wallHalfHeight = std::max(1.0F, stackHeight * 0.5F + 1.0F);
    const Real wallCenterY = options.floorTopY + wallHalfHeight;

    const ShapeResult boxShape = MakeBox(options.halfExtent, options.halfExtent);
    const ShapeResult floorShape = MakeBox(halfWidth, 0.5F);
    const ShapeResult wallShape = MakeBox(0.5F, wallHalfHeight);
    if (!boxShape.Ok() || !floorShape.Ok() || !wallShape.Ok()) {
        return false;
    }

    BodyDef floorDef{};
    floorDef.type = BodyType::Static;
    floorDef.shape = floorShape.shape;
    floorDef.transform = Transform2{Rot2{}, Vec2{0.0F, floorCenterY}};
    floorDef.density = 1.0F;
    floorDef.material = material;
    if (!world.AddBody(floorDef).Ok()) {
        return false;
    }

    for (const Real side : {-1.0F, 1.0F}) {
        BodyDef wallDef{};
        wallDef.type = BodyType::Static;
        wallDef.shape = wallShape.shape;
        wallDef.transform = Transform2{Rot2{}, Vec2{side * wallCenterX, wallCenterY}};
        wallDef.density = 1.0F;
        wallDef.material = material;
        if (!world.AddBody(wallDef).Ok()) {
            return false;
        }
    }
    const Real centerOffset = static_cast<Real>(options.columns - 1) * options.spacing * 0.5F;
    for (int row = 0; row < options.rows; ++row) {
        for (int column = 0; column < options.columns; ++column) {
            const Real x = static_cast<Real>(column) * options.spacing - centerOffset;
            const Real y = options.firstCenterY + static_cast<Real>(row) * options.spacing;
            BodyDef def{};
            def.type = BodyType::Dynamic;
            def.shape = boxShape.shape;
            def.transform = Transform2{Rot2{}, Vec2{x, y}};
            def.density = options.density;
            def.material = material;
            if (!world.AddBody(def).Ok()) {
                return false;
            }
        }
    }
    return true;
}

/// Builds a 5-column x 10-row (50-box) stack scene with a wider floor and walls.
[[nodiscard]] inline bool BuildStack50Boxes2D(World& world) {
    DenseGridOptions options{};
    options.columns = 5;
    options.rows = 10;
    return BuildDenseBoxGrid2D(world, options);
}

struct DenseGrid3DOptions {
    int columns = 10;
    int rows = 10;
    int layers = 5;
    Real spacing = 0.95F;
    Real halfExtent = 0.45F;
    Real firstCenterY = 1.0F;
    Real floorTopY = 0.0F;
    Real friction = 0.5F;
    Real floorFriction = 0.6F;
    Real restitution = 0.0F;
    Real density = 1.0F;
};

/// Fills an empty World3 with a deterministic contact-heavy 3D grid of dynamic
/// boxes resting on a static floor. Returns false on invalid options, a
/// non-empty world or any rejected body.
[[nodiscard]] inline bool BuildDenseBoxGrid3D(World3& world, const DenseGrid3DOptions& options) {
    if (world.BodyCount() != 0U || options.columns <= 0 || options.rows <= 0 ||
        options.layers <= 0 || options.halfExtent <= 0.0F ||
        options.spacing <= 2.0F * options.halfExtent ||
        options.firstCenterY <= options.floorTopY + options.halfExtent) {
        return false;
    }
    if (!world.SetGravity(Vec3{0.0F, -9.81F, 0.0F})) {
        return false;
    }
    Material boxMaterial{};
    boxMaterial.friction = options.friction;
    boxMaterial.restitution = options.restitution;
    Material floorMaterial = boxMaterial;
    floorMaterial.friction = options.floorFriction;

    const Shape3Result boxShape =
        MakeBox3(Vec3{options.halfExtent, options.halfExtent, options.halfExtent});
    const Real halfWidth =
        static_cast<Real>(options.columns) * options.spacing * 0.5F + options.spacing;
    const Real halfDepth =
        static_cast<Real>(options.rows) * options.spacing * 0.5F + options.spacing;
    const Shape3Result floorShape = MakeBox3(Vec3{halfWidth, 0.5F, halfDepth});
    if (!boxShape.Ok() || !floorShape.Ok()) {
        return false;
    }

    Body3Def floorDef{};
    floorDef.type = BodyType::Static;
    floorDef.shape = floorShape.shape;
    floorDef.transform = Transform3{Quat{}, Vec3{0.0F, options.floorTopY - 0.5F, 0.0F}};
    floorDef.density = 1.0F;
    floorDef.material = floorMaterial;
    if (!world.AddBody(floorDef).Ok()) {
        return false;
    }

    const Real offsetX = static_cast<Real>(options.columns - 1) * options.spacing * 0.5F;
    const Real offsetZ = static_cast<Real>(options.rows - 1) * options.spacing * 0.5F;
    for (int layer = 0; layer < options.layers; ++layer) {
        for (int row = 0; row < options.rows; ++row) {
            for (int column = 0; column < options.columns; ++column) {
                Body3Def def{};
                def.type = BodyType::Dynamic;
                def.shape = boxShape.shape;
                def.transform = Transform3{
                    Quat{}, Vec3{static_cast<Real>(column) * options.spacing - offsetX,
                                 options.firstCenterY + static_cast<Real>(layer) * options.spacing,
                                 static_cast<Real>(row) * options.spacing - offsetZ}};
                def.density = options.density;
                def.material = boxMaterial;
                if (!world.AddBody(def).Ok()) {
                    return false;
                }
            }
        }
    }
    return true;
}

} // namespace vectors::examples
