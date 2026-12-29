#pragma once

#include "vectors/collision/shapes3d.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

namespace vectors::detail {

/// Internal fixed-capacity convex hull mesh used by shape construction and EPA.
struct HullMesh3 {
    std::array<Vec3, kMaxHullVertices> vertices{};
    std::size_t vertexCount = 0U;
    std::array<HullFace3, kMaxHullFaces> faces{};
    std::size_t faceCount = 0U;
};

/// Stable squared-distance threshold for treating input points as duplicates.
inline constexpr Real kHullDuplicateTolerance = 1.0e-5F;

/// Builds an outward-oriented triangular convex hull from finite points.
/// Returns false when fewer than four non-coplanar unique points remain or when
/// the fixed-capacity mesh overflows.
[[nodiscard]] inline bool BuildConvexHull3(std::span<const Vec3> points,
                                           HullMesh3& outMesh) noexcept {
    if (points.size() < 4U) {
        return false;
    }

    std::array<Vec3, kMaxHullVertices> unique{};
    std::size_t uniqueCount = 0U;
    const Real duplicateToleranceSquared = kHullDuplicateTolerance * kHullDuplicateTolerance;
    for (const Vec3& point : points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            return false;
        }
        bool duplicate = false;
        for (std::size_t i = 0U; i < uniqueCount; ++i) {
            if ((point - unique[i]).LengthSquared() <= duplicateToleranceSquared) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            continue;
        }
        if (uniqueCount >= kMaxHullVertices) {
            return false;
        }
        unique[uniqueCount] = point;
        ++uniqueCount;
    }
    if (uniqueCount < 4U) {
        return false;
    }

    // Deterministic initial tetrahedron: farthest from p0, then farthest from
    // the line, then farthest from the plane.
    const std::size_t i0 = 0U;
    std::size_t i1 = 0U;
    Real bestDistanceSquared = -1.0F;
    for (std::size_t i = 1U; i < uniqueCount; ++i) {
        const Real distanceSquared = (unique[i] - unique[i0]).LengthSquared();
        if (distanceSquared > bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            i1 = i;
        }
    }
    if (bestDistanceSquared <= duplicateToleranceSquared) {
        return false;
    }

    std::size_t i2 = 0U;
    Real bestCrossSquared = -1.0F;
    for (std::size_t i = 0U; i < uniqueCount; ++i) {
        if (i == i0 || i == i1) {
            continue;
        }
        const Vec3 cross = Cross(unique[i1] - unique[i0], unique[i] - unique[i0]);
        const Real crossSquared = cross.LengthSquared();
        if (crossSquared > bestCrossSquared) {
            bestCrossSquared = crossSquared;
            i2 = i;
        }
    }
    if (bestCrossSquared <= duplicateToleranceSquared * duplicateToleranceSquared) {
        return false;
    }

    const Vec3 planeNormal = Cross(unique[i1] - unique[i0], unique[i2] - unique[i0]);
    const Real planeNormalLength = planeNormal.Length();
    if (planeNormalLength <= 0.0F) {
        return false;
    }
    std::size_t i3 = 0U;
    Real bestPlaneDistance = -1.0F;
    for (std::size_t i = 0U; i < uniqueCount; ++i) {
        if (i == i0 || i == i1 || i == i2) {
            continue;
        }
        const Real planeDistance =
            std::fabs(Dot(planeNormal, unique[i] - unique[i0])) / planeNormalLength;
        if (planeDistance > bestPlaneDistance) {
            bestPlaneDistance = planeDistance;
            i3 = i;
        }
    }
    if (bestPlaneDistance <= kHullPlaneTolerance) {
        return false;
    }

    const Vec3 interior = (unique[i0] + unique[i1] + unique[i2] + unique[i3]) * 0.25F;

    std::array<HullFace3, kMaxHullFaces> faces{};
    std::size_t faceCount = 0U;

    const auto appendFace = [&faces, &faceCount, &unique,
                             &interior](std::uint32_t a, std::uint32_t b,
                                        std::uint32_t c) noexcept -> bool {
        Vec3 normal = Cross(unique[b] - unique[a], unique[c] - unique[a]);
        if (normal.LengthSquared() <= 0.0F) {
            return false;
        }
        if (Dot(normal, interior - unique[a]) > 0.0F) {
            const std::uint32_t temporary = b;
            b = c;
            c = temporary;
        }
        if (faceCount >= kMaxHullFaces) {
            return false;
        }
        faces[faceCount] = HullFace3{a, b, c};
        ++faceCount;
        return true;
    };

    const auto tetraIndex = [](std::size_t slot) noexcept -> std::uint32_t {
        return static_cast<std::uint32_t>(slot);
    };
    const std::uint32_t t0 = tetraIndex(i0);
    const std::uint32_t t1 = tetraIndex(i1);
    const std::uint32_t t2 = tetraIndex(i2);
    const std::uint32_t t3 = tetraIndex(i3);
    if (!appendFace(t0, t1, t2) || !appendFace(t0, t3, t1) || !appendFace(t0, t2, t3) ||
        !appendFace(t1, t3, t2)) {
        return false;
    }

    struct Edge {
        std::uint32_t from = 0U;
        std::uint32_t to = 0U;
    };
    std::array<bool, kMaxHullFaces> visible{};
    std::array<HullFace3, kMaxHullFaces> nextFaces{};
    std::array<Edge, 3U * kMaxHullFaces> boundary{};

    for (std::size_t pointIndex = 0U; pointIndex < uniqueCount; ++pointIndex) {
        if (pointIndex == i0 || pointIndex == i1 || pointIndex == i2 || pointIndex == i3) {
            continue;
        }
        const Vec3& point = unique[pointIndex];
        bool anyVisible = false;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            const HullFace3& face = faces[fi];
            const Vec3 normal =
                Cross(unique[face.b] - unique[face.a], unique[face.c] - unique[face.a]);
            const Real normalLength = normal.Length();
            const Real signedDistance =
                normalLength > 0.0F ? Dot(normal, point - unique[face.a]) / normalLength : 0.0F;
            visible[fi] = signedDistance > kHullPlaneTolerance;
            anyVisible = anyVisible || visible[fi];
        }
        if (!anyVisible) {
            continue;
        }

        std::size_t boundaryCount = 0U;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            if (!visible[fi]) {
                continue;
            }
            const HullFace3& face = faces[fi];
            const std::uint32_t edgeFrom[3] = {face.a, face.b, face.c};
            const std::uint32_t edgeTo[3] = {face.b, face.c, face.a};
            for (std::size_t e = 0U; e < 3U; ++e) {
                bool sharedInsideVisible = false;
                for (std::size_t other = 0U; other < faceCount; ++other) {
                    if (other == fi || !visible[other]) {
                        continue;
                    }
                    const HullFace3& otherFace = faces[other];
                    const std::uint32_t otherFrom[3] = {otherFace.a, otherFace.b, otherFace.c};
                    const std::uint32_t otherTo[3] = {otherFace.b, otherFace.c, otherFace.a};
                    for (std::size_t oe = 0U; oe < 3U; ++oe) {
                        if (otherFrom[oe] == edgeTo[e] && otherTo[oe] == edgeFrom[e]) {
                            sharedInsideVisible = true;
                            break;
                        }
                    }
                    if (sharedInsideVisible) {
                        break;
                    }
                }
                if (!sharedInsideVisible) {
                    if (boundaryCount >= boundary.size()) {
                        return false;
                    }
                    boundary[boundaryCount] = Edge{edgeFrom[e], edgeTo[e]};
                    ++boundaryCount;
                }
            }
        }

        std::size_t nextCount = 0U;
        for (std::size_t fi = 0U; fi < faceCount; ++fi) {
            if (!visible[fi]) {
                if (nextCount >= kMaxHullFaces) {
                    return false;
                }
                nextFaces[nextCount] = faces[fi];
                ++nextCount;
            }
        }
        const std::uint32_t newVertex = static_cast<std::uint32_t>(pointIndex);
        for (std::size_t bi = 0U; bi < boundaryCount; ++bi) {
            Vec3 normal = Cross(unique[boundary[bi].to] - unique[boundary[bi].from],
                                unique[newVertex] - unique[boundary[bi].from]);
            if (normal.LengthSquared() <= 0.0F) {
                continue;
            }
            std::uint32_t a = boundary[bi].from;
            std::uint32_t b = boundary[bi].to;
            std::uint32_t c = newVertex;
            if (Dot(normal, interior - unique[a]) > 0.0F) {
                const std::uint32_t temporary = b;
                b = c;
                c = temporary;
            }
            if (nextCount >= kMaxHullFaces) {
                return false;
            }
            nextFaces[nextCount] = HullFace3{a, b, c};
            ++nextCount;
        }

        faces = nextFaces;
        faceCount = nextCount;
        if (faceCount < 4U) {
            return false;
        }
    }

    // Compact vertices to those actually referenced by final faces.
    std::array<bool, kMaxHullVertices> used{};
    for (std::size_t fi = 0U; fi < faceCount; ++fi) {
        used[faces[fi].a] = true;
        used[faces[fi].b] = true;
        used[faces[fi].c] = true;
    }
    std::array<std::uint32_t, kMaxHullVertices> remap{};
    std::size_t outputCount = 0U;
    for (std::size_t i = 0U; i < uniqueCount; ++i) {
        if (!used[i]) {
            continue;
        }
        remap[i] = static_cast<std::uint32_t>(outputCount);
        outMesh.vertices[outputCount] = unique[i];
        ++outputCount;
    }
    outMesh.vertexCount = outputCount;
    outMesh.faceCount = faceCount;
    for (std::size_t fi = 0U; fi < faceCount; ++fi) {
        outMesh.faces[fi] = HullFace3{remap[faces[fi].a], remap[faces[fi].b], remap[faces[fi].c]};
    }
    return outputCount >= 4U && faceCount >= 4U;
}

} // namespace vectors::detail
