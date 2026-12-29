#include "vectors/collision/shapes3d.hpp"

#include "collision/hull3_internal.hpp"

#include <algorithm>
#include <cmath>

namespace vectors {

namespace {

[[nodiscard]] bool IsFinite(Real value) noexcept {
    return std::isfinite(value);
}

[[nodiscard]] bool IsFiniteVec3(const Vec3& value) noexcept {
    return IsFinite(value.x) && IsFinite(value.y) && IsFinite(value.z);
}

[[nodiscard]] bool ValidateHull(const ConvexHull& hull) noexcept {
    if (hull.vertexCount < 4U || hull.vertexCount > kMaxHullVertices) {
        return false;
    }
    if (hull.faceCount < 4U || hull.faceCount > kMaxHullFaces) {
        return false;
    }
    for (std::size_t i = 0U; i < hull.vertexCount; ++i) {
        if (!IsFiniteVec3(hull.vertices[i])) {
            return false;
        }
    }
    Real signedVolumeTimesSix = 0.0F;
    for (std::size_t fi = 0U; fi < hull.faceCount; ++fi) {
        const HullFace3& face = hull.faces[fi];
        if (face.a >= hull.vertexCount || face.b >= hull.vertexCount ||
            face.c >= hull.vertexCount) {
            return false;
        }
        if (face.a == face.b || face.b == face.c || face.a == face.c) {
            return false;
        }
        const Vec3& a = hull.vertices[face.a];
        const Vec3& b = hull.vertices[face.b];
        const Vec3& c = hull.vertices[face.c];
        const Vec3 normal = Cross(b - a, c - a);
        const Real normalLength = normal.Length();
        if (normalLength <= 0.0F) {
            return false;
        }
        for (std::size_t vi = 0U; vi < hull.vertexCount; ++vi) {
            const Real signedDistance = Dot(normal, hull.vertices[vi] - a) / normalLength;
            if (signedDistance > kHullPlaneTolerance) {
                return false;
            }
        }
        signedVolumeTimesSix += Dot(a, Cross(b, c));
    }
    const Real signedVolume = signedVolumeTimesSix / 6.0F;
    return signedVolume > kHullVolumeTolerance;
}

} // namespace

Shape3Result MakeSphere(Real radius) noexcept {
    Shape3Result result{};
    if (!IsFinite(radius)) {
        result.error = Shape3Error::NonFiniteValue;
        return result;
    }
    if (radius <= kShape3LengthTolerance) {
        result.error = Shape3Error::InvalidRadius;
        return result;
    }
    result.shape.type = Shape3Type::Sphere;
    result.shape.sphere.radius = radius;
    return result;
}

Shape3Result MakeBox3(const Vec3& halfExtents) noexcept {
    Shape3Result result{};
    if (!IsFiniteVec3(halfExtents)) {
        result.error = Shape3Error::NonFiniteValue;
        return result;
    }
    if (halfExtents.x <= kShape3LengthTolerance || halfExtents.y <= kShape3LengthTolerance ||
        halfExtents.z <= kShape3LengthTolerance) {
        result.error = Shape3Error::InvalidHalfExtents;
        return result;
    }
    result.shape.type = Shape3Type::Box;
    result.shape.box.halfExtents = halfExtents;
    return result;
}

Shape3Result MakeCapsule(Real radius, Real halfHeight) noexcept {
    Shape3Result result{};
    if (!IsFinite(radius) || !IsFinite(halfHeight)) {
        result.error = Shape3Error::NonFiniteValue;
        return result;
    }
    if (radius <= kShape3LengthTolerance) {
        result.error = Shape3Error::InvalidRadius;
        return result;
    }
    if (halfHeight < 0.0F) {
        result.error = Shape3Error::InvalidCapsule;
        return result;
    }
    result.shape.type = Shape3Type::Capsule;
    result.shape.capsule.radius = radius;
    result.shape.capsule.halfHeight = halfHeight;
    return result;
}

Shape3Result MakeConvexHull(std::span<const Vec3> points) noexcept {
    Shape3Result result{};
    if (points.size() < 4U) {
        result.error = Shape3Error::TooFewVertices;
        return result;
    }
    if (points.size() > kMaxHullVertices) {
        result.error = Shape3Error::TooManyVertices;
        return result;
    }
    for (const Vec3& point : points) {
        if (!IsFiniteVec3(point)) {
            result.error = Shape3Error::NonFiniteValue;
            return result;
        }
    }

    detail::HullMesh3 mesh{};
    if (!detail::BuildConvexHull3(points, mesh)) {
        result.error = Shape3Error::DegenerateHull;
        return result;
    }
    ConvexHull hull{};
    hull.vertexCount = mesh.vertexCount;
    for (std::size_t i = 0U; i < mesh.vertexCount; ++i) {
        hull.vertices[i] = mesh.vertices[i];
    }
    hull.faceCount = mesh.faceCount;
    for (std::size_t i = 0U; i < mesh.faceCount; ++i) {
        hull.faces[i] = mesh.faces[i];
    }
    result.shape.type = Shape3Type::ConvexHull;
    result.shape.hull = hull;
    return result;
}

bool IsValidShape3(const Shape3& shape) noexcept {
    switch (shape.type) {
    case Shape3Type::Sphere:
        return IsFinite(shape.sphere.radius) && shape.sphere.radius > kShape3LengthTolerance;
    case Shape3Type::Capsule:
        return IsFinite(shape.capsule.radius) && IsFinite(shape.capsule.halfHeight) &&
               shape.capsule.radius > kShape3LengthTolerance && shape.capsule.halfHeight >= 0.0F;
    case Shape3Type::Box:
        return IsFiniteVec3(shape.box.halfExtents) &&
               shape.box.halfExtents.x > kShape3LengthTolerance &&
               shape.box.halfExtents.y > kShape3LengthTolerance &&
               shape.box.halfExtents.z > kShape3LengthTolerance;
    case Shape3Type::ConvexHull:
        return ValidateHull(shape.hull);
    }
    return false;
}

const char* Shape3ErrorName(Shape3Error error) noexcept {
    switch (error) {
    case Shape3Error::None:
        return "none";
    case Shape3Error::NonFiniteValue:
        return "non-finite value";
    case Shape3Error::InvalidRadius:
        return "invalid radius";
    case Shape3Error::InvalidHalfExtents:
        return "invalid half extents";
    case Shape3Error::InvalidCapsule:
        return "invalid capsule";
    case Shape3Error::InvalidDensity:
        return "invalid density";
    case Shape3Error::TooFewVertices:
        return "too few vertices";
    case Shape3Error::TooManyVertices:
        return "too many vertices";
    case Shape3Error::DegenerateHull:
        return "degenerate hull";
    }
    return "unknown shape error";
}

Vec3 SupportPoint(const Shape3& shape, const Vec3& localDirection) noexcept {
    const Vec3 unitDirection = localDirection.LengthSquared() > 0.0F
                                   ? localDirection.NormalizedOrZero()
                                   : Vec3{1.0F, 0.0F, 0.0F};
    switch (shape.type) {
    case Shape3Type::Sphere:
        return unitDirection * shape.sphere.radius;
    case Shape3Type::Capsule: {
        const Real endpointY =
            localDirection.y >= 0.0F ? shape.capsule.halfHeight : -shape.capsule.halfHeight;
        return Vec3{0.0F, endpointY, 0.0F} + unitDirection * shape.capsule.radius;
    }
    case Shape3Type::Box: {
        const Vec3& extents = shape.box.halfExtents;
        return Vec3{localDirection.x >= 0.0F ? extents.x : -extents.x,
                    localDirection.y >= 0.0F ? extents.y : -extents.y,
                    localDirection.z >= 0.0F ? extents.z : -extents.z};
    }
    case Shape3Type::ConvexHull: {
        const ConvexHull& hull = shape.hull;
        Vec3 best = hull.vertices[0];
        Real bestProjection = Dot(best, localDirection);
        for (std::size_t i = 1U; i < hull.vertexCount; ++i) {
            const Real projection = Dot(hull.vertices[i], localDirection);
            if (projection > bestProjection) {
                bestProjection = projection;
                best = hull.vertices[i];
            }
        }
        return best;
    }
    }
    return Vec3{};
}

Vec3 SupportPoint(const Shape3& shape, const Transform3& transform,
                  const Vec3& worldDirection) noexcept {
    const Vec3 localDirection = transform.InverseTransformVector(worldDirection);
    return transform.TransformPoint(SupportPoint(shape, localDirection));
}

AABB3 ComputeWorldAabb(const Shape3& shape, const Transform3& transform) noexcept {
    if (!IsValidShape3(shape)) {
        return AABB3{};
    }
    switch (shape.type) {
    case Shape3Type::Sphere: {
        const Real radius = shape.sphere.radius;
        const Vec3 offset{radius, radius, radius};
        return AABB3{transform.Translation() - offset, transform.Translation() + offset};
    }
    case Shape3Type::Capsule: {
        const Vec3 axis = transform.TransformVector(Vec3{0.0F, shape.capsule.halfHeight, 0.0F});
        const Vec3 center = transform.Translation();
        const Vec3 radiusOffset{shape.capsule.radius, shape.capsule.radius, shape.capsule.radius};
        const Vec3 endA = center - axis;
        const Vec3 endB = center + axis;
        return AABB3{ComponentMin(endA, endB) - radiusOffset,
                     ComponentMax(endA, endB) + radiusOffset};
    }
    case Shape3Type::Box: {
        const Mat3 rotation = transform.Rotation().ToMat3();
        const Vec3& h = shape.box.halfExtents;
        const Vec3 worldExtents = ComponentAbs(rotation.columns[0]) * h.x +
                                  ComponentAbs(rotation.columns[1]) * h.y +
                                  ComponentAbs(rotation.columns[2]) * h.z;
        const Vec3 center = transform.Translation();
        return AABB3{center - worldExtents, center + worldExtents};
    }
    case Shape3Type::ConvexHull: {
        const ConvexHull& hull = shape.hull;
        Vec3 minimum = transform.TransformPoint(hull.vertices[0]);
        Vec3 maximum = minimum;
        for (std::size_t i = 1U; i < hull.vertexCount; ++i) {
            const Vec3 point = transform.TransformPoint(hull.vertices[i]);
            minimum = ComponentMin(minimum, point);
            maximum = ComponentMax(maximum, point);
        }
        return AABB3{minimum, maximum};
    }
    }
    return AABB3{};
}

} // namespace vectors
