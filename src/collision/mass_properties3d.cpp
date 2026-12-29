#include "vectors/collision/mass_properties3d.hpp"

#include <cmath>

namespace vectors {

namespace {

[[nodiscard]] MassProperties3Result ErrorResult(Shape3Error error) noexcept {
    MassProperties3Result result{};
    result.error = error;
    return result;
}

[[nodiscard]] MassProperties3 Finish(Real mass, const Vec3& centerOfMass,
                                     const Mat3& inertia) noexcept {
    MassProperties3 properties{};
    properties.mass = mass;
    properties.inverseMass = mass > 0.0F ? 1.0F / mass : 0.0F;
    properties.centerOfMass = centerOfMass;
    properties.inertia = inertia;
    if (!inertia.TryInverse(properties.inverseInertia)) {
        properties.inverseInertia = Mat3::Zero();
    }
    return properties;
}

[[nodiscard]] Mat3 DiagonalInertia(Real xx, Real yy, Real zz) noexcept {
    return Mat3::Diagonal(Vec3{xx, yy, zz});
}

[[nodiscard]] Mat3 OuterProduct(const Vec3& a, const Vec3& b) noexcept {
    return Mat3{Vec3{a.x * b.x, a.x * b.y, a.x * b.z}, Vec3{a.y * b.x, a.y * b.y, a.y * b.z},
                Vec3{a.z * b.x, a.z * b.y, a.z * b.z}};
}

[[nodiscard]] Real Determinant3(const Vec3& a, const Vec3& b, const Vec3& c) noexcept {
    return Dot(a, Cross(b, c));
}

} // namespace

MassProperties3Result ComputeMassProperties(const Shape3& shape, Real density) noexcept {
    if (!std::isfinite(density)) {
        return ErrorResult(Shape3Error::NonFiniteValue);
    }
    if (density <= 0.0F) {
        return ErrorResult(Shape3Error::InvalidDensity);
    }
    if (!IsValidShape3(shape)) {
        return ErrorResult(Shape3Error::DegenerateHull);
    }

    switch (shape.type) {
    case Shape3Type::Sphere: {
        const Real radius = shape.sphere.radius;
        const Real mass = density * (4.0F / 3.0F) * kPi * radius * radius * radius;
        const Real inertiaScalar = 0.4F * mass * radius * radius;
        return MassProperties3Result{
            Finish(mass, Vec3{}, DiagonalInertia(inertiaScalar, inertiaScalar, inertiaScalar)),
            Shape3Error::None};
    }
    case Shape3Type::Box: {
        const Vec3& h = shape.box.halfExtents;
        const Real width = 2.0F * h.x;
        const Real height = 2.0F * h.y;
        const Real depth = 2.0F * h.z;
        const Real mass = density * width * height * depth;
        const Real factor = mass / 12.0F;
        const Real inertiaX = factor * (height * height + depth * depth);
        const Real inertiaY = factor * (width * width + depth * depth);
        const Real inertiaZ = factor * (width * width + height * height);
        return MassProperties3Result{
            Finish(mass, Vec3{}, DiagonalInertia(inertiaX, inertiaY, inertiaZ)), Shape3Error::None};
    }
    case Shape3Type::Capsule: {
        const Real radius = shape.capsule.radius;
        const Real halfHeight = shape.capsule.halfHeight;
        const Real radiusSquared = radius * radius;
        const Real cylinderVolume = 2.0F * kPi * radiusSquared * halfHeight;
        const Real hemisphereVolume = (2.0F / 3.0F) * kPi * radiusSquared * radius;
        const Real cylinderMass = density * cylinderVolume;
        const Real hemisphereMass = density * hemisphereVolume;
        const Real mass = cylinderMass + 2.0F * hemisphereMass;

        const Real cylinderInertiaY = 0.5F * cylinderMass * radiusSquared;
        const Real cylinderInertiaX =
            cylinderMass * (3.0F * radiusSquared + 4.0F * halfHeight * halfHeight) / 12.0F;

        const Real hemisphereCentroidOffset = 3.0F * radius / 8.0F;
        const Real hemisphereInertiaPerpCenter = 0.4F * hemisphereMass * radiusSquared;
        const Real hemisphereInertiaPerpCentroid =
            hemisphereInertiaPerpCenter -
            hemisphereMass * hemisphereCentroidOffset * hemisphereCentroidOffset;
        const Real hemisphereInertiaAxis = 0.4F * hemisphereMass * radiusSquared;
        const Real offset = halfHeight + hemisphereCentroidOffset;
        const Real hemispherePairInertiaX =
            2.0F * (hemisphereInertiaPerpCentroid + hemisphereMass * offset * offset);
        const Real hemispherePairInertiaY = 2.0F * hemisphereInertiaAxis;

        const Real inertiaX = cylinderInertiaX + hemispherePairInertiaX;
        const Real inertiaY = cylinderInertiaY + hemispherePairInertiaY;
        return MassProperties3Result{
            Finish(mass, Vec3{}, DiagonalInertia(inertiaX, inertiaY, inertiaX)), Shape3Error::None};
    }
    case Shape3Type::ConvexHull: {
        const ConvexHull& hull = shape.hull;
        Vec3 reference{};
        for (std::size_t i = 0U; i < hull.vertexCount; ++i) {
            reference += hull.vertices[i];
        }
        reference /= static_cast<Real>(hull.vertexCount);

        Real totalVolume = 0.0F;
        Vec3 centroidNumerator{};
        Mat3 secondMoment = Mat3::Zero();
        for (std::size_t fi = 0U; fi < hull.faceCount; ++fi) {
            const HullFace3& face = hull.faces[fi];
            const Vec3 d = hull.vertices[face.a] - reference;
            const Vec3 e = hull.vertices[face.b] - reference;
            const Vec3 f = hull.vertices[face.c] - reference;
            const Real signedVolume = Determinant3(d, e, f) / 6.0F;
            totalVolume += signedVolume;
            const Vec3 sum = d + e + f;
            centroidNumerator += sum * (signedVolume * 0.25F);
            const Mat3 localMoment = (OuterProduct(d, d) + OuterProduct(e, e) + OuterProduct(f, f) +
                                      OuterProduct(sum, sum)) *
                                     (signedVolume / 20.0F);
            secondMoment = secondMoment + localMoment;
        }
        if (totalVolume <= kHullVolumeTolerance) {
            return ErrorResult(Shape3Error::DegenerateHull);
        }
        const Vec3 centroidRelative = centroidNumerator / totalVolume;
        const Real mass = density * totalVolume;
        const Vec3 centerOfMass = reference + centroidRelative;
        const Mat3 centralSecondMoment =
            secondMoment * density - OuterProduct(centroidRelative, centroidRelative) * mass;
        const Real trace = centralSecondMoment.Trace();
        const Mat3 inertia = Mat3::Diagonal(Vec3{trace, trace, trace}) - centralSecondMoment;
        return MassProperties3Result{Finish(mass, centerOfMass, inertia), Shape3Error::None};
    }
    }
    return ErrorResult(Shape3Error::DegenerateHull);
}

} // namespace vectors
