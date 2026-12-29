#include "vectors/collision/mass_properties.hpp"

#include <cmath>

namespace vectors {

namespace {

[[nodiscard]] MassPropertiesResult ErrorResult(ShapeError error) noexcept {
    MassPropertiesResult result{};
    result.error = error;
    return result;
}

[[nodiscard]] MassProperties Finish(Real mass, Real momentOfInertia,
                                    const Vec2& centroid) noexcept {
    MassProperties properties{};
    properties.mass = mass;
    properties.inverseMass = mass > 0.0F ? 1.0F / mass : 0.0F;
    properties.momentOfInertia = momentOfInertia;
    properties.inverseMomentOfInertia = momentOfInertia > 0.0F ? 1.0F / momentOfInertia : 0.0F;
    properties.centroid = centroid;
    return properties;
}

} // namespace

MassPropertiesResult ComputeMassProperties(const Shape& shape, Real density) noexcept {
    if (!std::isfinite(density)) {
        return ErrorResult(ShapeError::NonFiniteValue);
    }
    if (density <= 0.0F) {
        return ErrorResult(ShapeError::InvalidDensity);
    }
    if (!IsValidShape(shape)) {
        return ErrorResult(ShapeError::DegeneratePolygon);
    }

    MassPropertiesResult result{};
    switch (shape.type) {
    case ShapeType::Circle: {
        const Real radius = shape.circle.radius;
        const Real mass = density * kPi * radius * radius;
        const Real inertia = 0.5F * mass * radius * radius;
        result.properties = Finish(mass, inertia, Vec2{});
        return result;
    }
    case ShapeType::Box: {
        const Real width = 2.0F * shape.box.halfWidth;
        const Real height = 2.0F * shape.box.halfHeight;
        const Real mass = density * width * height;
        const Real inertia = mass * (width * width + height * height) / 12.0F;
        result.properties = Finish(mass, inertia, Vec2{});
        return result;
    }
    case ShapeType::ConvexPolygon: {
        const ConvexPolygon& polygon = shape.polygon;
        Real twiceArea = 0.0F;
        Real centroidX = 0.0F;
        Real centroidY = 0.0F;
        for (std::size_t i = 0U; i < polygon.vertexCount; ++i) {
            const Vec2& a = polygon.vertices[i];
            const Vec2& b = polygon.vertices[(i + 1U) % polygon.vertexCount];
            const Real cross = Cross(a, b);
            twiceArea += cross;
            centroidX += (a.x + b.x) * cross;
            centroidY += (a.y + b.y) * cross;
        }

        const Real area = 0.5F * twiceArea;
        if (area <= kPolygonAreaTolerance) {
            return ErrorResult(ShapeError::DegeneratePolygon);
        }

        const Vec2 centroid{centroidX / (6.0F * area), centroidY / (6.0F * area)};
        const Real mass = density * area;

        // Integrate about the centroid directly. Computing about the origin and
        // subtracting m * |c|^2 loses precision in float for offset polygons.
        Real inertiaNumerator = 0.0F;
        for (std::size_t i = 0U; i < polygon.vertexCount; ++i) {
            const Vec2 a = polygon.vertices[i] - centroid;
            const Vec2 b = polygon.vertices[(i + 1U) % polygon.vertexCount] - centroid;
            const Real cross = Cross(a, b);
            inertiaNumerator += cross * (Dot(a, a) + Dot(a, b) + Dot(b, b));
        }
        Real inertia = density * inertiaNumerator / 12.0F;
        if (inertia < 0.0F && inertia > -kShapeLengthTolerance) {
            inertia = 0.0F;
        }
        result.properties = Finish(mass, inertia, centroid);
        return result;
    }
    }
    return ErrorResult(ShapeError::DegeneratePolygon);
}

} // namespace vectors
