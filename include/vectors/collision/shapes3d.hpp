#pragma once

#include "vectors/math/aabb3.hpp"
#include "vectors/math/real.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace vectors {

/// Smallest accepted 3D shape dimension (radius or half extent) in meters.
inline constexpr Real kShape3LengthTolerance = 1.0e-5F;

/// Maximum number of vertices stored inline by a 3D convex hull.
inline constexpr std::size_t kMaxHullVertices = 32U;

/// Maximum number of triangular faces stored inline by a 3D convex hull.
/// A convex polyhedron with V vertices has at most 2V - 4 triangular faces.
inline constexpr std::size_t kMaxHullFaces = 64U;

/// Plane distance tolerance in meters used while building and validating hulls.
inline constexpr Real kHullPlaneTolerance = 1.0e-5F;

/// Smallest accepted convex hull volume in cubic meters.
inline constexpr Real kHullVolumeTolerance = 1.0e-8F;

enum class Shape3Type : std::uint8_t {
    Sphere = 0,
    Capsule = 1,
    Box = 2,
    ConvexHull = 3,
};

enum class Shape3Error : std::uint8_t {
    None,
    NonFiniteValue,
    InvalidRadius,
    InvalidHalfExtents,
    InvalidCapsule,
    InvalidDensity,
    TooFewVertices,
    TooManyVertices,
    DegenerateHull,
};

/// Solid sphere centered at its local origin.
struct Sphere {
    Real radius = 0.0F;
};

/// Oriented box centered at its local origin.
struct Box3 {
    Vec3 halfExtents{};
};

/// Capsule aligned with the local Y axis. The center segment runs from
/// (0, -halfHeight, 0) to (0, +halfHeight, 0) and is inflated by radius.
struct Capsule {
    Real radius = 0.0F;
    Real halfHeight = 0.0F;
};

/// Triangular hull face with counter-clockwise (outward) vertex indices.
struct HullFace3 {
    std::uint32_t a = 0U;
    std::uint32_t b = 0U;
    std::uint32_t c = 0U;
};

/// Convex polyhedron with valid outward-oriented triangular faces.
struct ConvexHull {
    std::array<Vec3, kMaxHullVertices> vertices{};
    std::size_t vertexCount = 0U;
    std::array<HullFace3, kMaxHullFaces> faces{};
    std::size_t faceCount = 0U;
};

/// Value-type 3D shape container. Construct through MakeSphere/MakeCapsule/
/// MakeBox3/MakeConvexHull so invalid geometry is rejected with an explicit error.
struct Shape3 {
    Shape3Type type = Shape3Type::Sphere;
    Sphere sphere{};
    Box3 box{};
    Capsule capsule{};
    ConvexHull hull{};
};

struct Shape3Result {
    Shape3 shape{};
    Shape3Error error = Shape3Error::None;

    [[nodiscard]] constexpr bool Ok() const noexcept {
        return error == Shape3Error::None;
    }
};

[[nodiscard]] Shape3Result MakeSphere(Real radius) noexcept;
[[nodiscard]] Shape3Result MakeBox3(const Vec3& halfExtents) noexcept;
[[nodiscard]] Shape3Result MakeCapsule(Real radius, Real halfHeight) noexcept;

/// Builds a convex hull from an arbitrary finite point cloud. Duplicate and
/// interior points are discarded; coplanar face points are merged. Fails with
/// DegenerateHull when fewer than four non-coplanar points remain.
[[nodiscard]] Shape3Result MakeConvexHull(std::span<const Vec3> points) noexcept;

[[nodiscard]] bool IsValidShape3(const Shape3& shape) noexcept;
[[nodiscard]] const char* Shape3ErrorName(Shape3Error error) noexcept;

/// Returns the tight world-space AABB of a valid 3D shape under a rigid transform.
[[nodiscard]] AABB3 ComputeWorldAabb(const Shape3& shape, const Transform3& transform) noexcept;

/// Returns the farthest point of a valid shape in a local-space direction.
[[nodiscard]] Vec3 SupportPoint(const Shape3& shape, const Vec3& localDirection) noexcept;

/// Returns the farthest world-space point of a valid shape in a world direction.
[[nodiscard]] Vec3 SupportPoint(const Shape3& shape, const Transform3& transform,
                                const Vec3& worldDirection) noexcept;

} // namespace vectors
