#include "renderer3d.hpp"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <utility>

namespace vectors::sandbox {

namespace {

constexpr int kSphereSlices = 16;
constexpr int kSphereStacks = 8;
constexpr int kCapsuleSlices = 16;
constexpr int kOutlineSegments = 32;
constexpr float kPi = 3.14159265358979323846F;
constexpr float kTwoPi = 2.0F * kPi;

const char* const kVertexShaderSource = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec4 aColor;
uniform mat4 uViewProjection;
out vec4 vColor;
void main() {
    gl_Position = uViewProjection * vec4(aPosition, 1.0);
    vColor = aColor;
}
)GLSL";

const char* const kFragmentShaderSource = R"GLSL(
#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main() {
    FragColor = vColor;
}
)GLSL";

unsigned int CompileShader(unsigned int type, const char* source) {
    const unsigned int shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    int compiled = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
    if (compiled == GL_FALSE) {
        char log[1024] = {};
        int length = 0;
        glGetShaderInfoLog(shader, static_cast<int>(sizeof(log)), &length, log);
        std::fprintf(stderr, "3d shader compile failed: %.*s\n", length, log);
        glDeleteShader(shader);
        return 0U;
    }
    return shader;
}

void MultiplyMatrices(const float* lhs, const float* rhs, float* out) {
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0F;
            for (int k = 0; k < 4; ++k) {
                sum += lhs[k * 4 + row] * rhs[column * 4 + k];
            }
            out[column * 4 + row] = sum;
        }
    }
}

Vec3 CirclePoint(Real radius, Real angle, int plane) {
    const Real c = radius * std::cos(angle);
    const Real s = radius * std::sin(angle);
    if (plane == 0) {
        return Vec3{c, s, 0.0F};
    }
    if (plane == 1) {
        return Vec3{c, 0.0F, s};
    }
    return Vec3{0.0F, c, s};
}

} // namespace

Renderer3D::~Renderer3D() {
    Shutdown();
}

bool Renderer3D::Initialize() {
    if (initialized_) {
        return true;
    }
    const unsigned int vertexShader = CompileShader(GL_VERTEX_SHADER, kVertexShaderSource);
    if (vertexShader == 0U) {
        return false;
    }
    const unsigned int fragmentShader = CompileShader(GL_FRAGMENT_SHADER, kFragmentShaderSource);
    if (fragmentShader == 0U) {
        glDeleteShader(vertexShader);
        return false;
    }

    program_ = glCreateProgram();
    glAttachShader(program_, vertexShader);
    glAttachShader(program_, fragmentShader);
    glLinkProgram(program_);
    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    int linked = 0;
    glGetProgramiv(program_, GL_LINK_STATUS, &linked);
    if (linked == GL_FALSE) {
        char log[1024] = {};
        int length = 0;
        glGetProgramInfoLog(program_, static_cast<int>(sizeof(log)), &length, log);
        std::fprintf(stderr, "3d shader link failed: %.*s\n", length, log);
        glDeleteProgram(program_);
        program_ = 0U;
        return false;
    }

    viewProjectionLocation_ = static_cast<int>(glGetUniformLocation(program_, "uViewProjection"));
    if (viewProjectionLocation_ < 0) {
        std::fprintf(stderr, "3d shader uniform uViewProjection not found\n");
        Shutdown();
        return false;
    }
    if (!CreateGpuBuffer(lineBuffer_) || !CreateGpuBuffer(triangleBuffer_)) {
        Shutdown();
        return false;
    }

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    initialized_ = true;
    return true;
}

void Renderer3D::Shutdown() noexcept {
    if (program_ != 0U) {
        glDeleteProgram(program_);
        program_ = 0U;
    }
    DestroyGpuBuffer(lineBuffer_);
    DestroyGpuBuffer(triangleBuffer_);
    viewProjectionLocation_ = -1;
    initialized_ = false;
}

bool Renderer3D::CreateGpuBuffer(GpuBuffer& buffer) {
    glGenVertexArrays(1, &buffer.vertexArray);
    glGenBuffers(1, &buffer.vertexBuffer);
    if (buffer.vertexArray == 0U || buffer.vertexBuffer == 0U) {
        return false;
    }
    glBindVertexArray(buffer.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, buffer.vertexBuffer);
    glBufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_DYNAMIC_DRAW);
    constexpr int kStride = static_cast<int>(sizeof(Vertex));
    constexpr int kPositionOffset = 0;
    constexpr int kColorOffset = static_cast<int>(offsetof(Vertex, red));
    glEnableVertexAttribArray(0U);
    glVertexAttribPointer(
        0U, 3, GL_FLOAT, GL_FALSE, kStride,
        reinterpret_cast<const void*>(static_cast<std::uintptr_t>(kPositionOffset)));
    glEnableVertexAttribArray(1U);
    glVertexAttribPointer(1U, 4, GL_FLOAT, GL_FALSE, kStride,
                          reinterpret_cast<const void*>(static_cast<std::uintptr_t>(kColorOffset)));
    glBindVertexArray(0U);
    glBindBuffer(GL_ARRAY_BUFFER, 0U);
    return true;
}

void Renderer3D::DestroyGpuBuffer(GpuBuffer& buffer) noexcept {
    if (buffer.vertexBuffer != 0U) {
        glDeleteBuffers(1, &buffer.vertexBuffer);
        buffer.vertexBuffer = 0U;
    }
    if (buffer.vertexArray != 0U) {
        glDeleteVertexArrays(1, &buffer.vertexArray);
        buffer.vertexArray = 0U;
    }
}

void Renderer3D::Begin(const OrbitCamera3& camera, float aspect) {
    lines_.clear();
    triangles_.clear();
    const float pitch = std::clamp(camera.pitch, -1.45F, 1.45F);
    const float distance = std::max(camera.distance, 0.2F);
    const float cosPitch = std::cos(pitch);
    const Vec3 eye = camera.target + Vec3{std::sin(camera.yaw) * cosPitch, std::sin(pitch),
                                          std::cos(camera.yaw) * cosPitch} *
                                         distance;
    const Vec3 forward = (camera.target - eye).NormalizedOrZero();
    const Vec3 right = Cross(forward, Vec3{0.0F, 1.0F, 0.0F}).NormalizedOrZero();
    const Vec3 up = Cross(right, forward);

    float view[16] = {};
    view[0] = right.x;
    view[1] = up.x;
    view[2] = -forward.x;
    view[3] = 0.0F;
    view[4] = right.y;
    view[5] = up.y;
    view[6] = -forward.y;
    view[7] = 0.0F;
    view[8] = right.z;
    view[9] = up.z;
    view[10] = -forward.z;
    view[11] = 0.0F;
    view[12] = -Dot(right, eye);
    view[13] = -Dot(up, eye);
    view[14] = Dot(forward, eye);
    view[15] = 1.0F;

    const float safeAspect = aspect > 0.0001F ? aspect : 1.0F;
    const float nearPlane = 0.05F;
    const float farPlane = 250.0F;
    const float f = 1.0F / std::tan(camera.fovY * 0.5F);
    float projection[16] = {};
    projection[0] = f / safeAspect;
    projection[5] = f;
    projection[10] = (farPlane + nearPlane) / (nearPlane - farPlane);
    projection[11] = -1.0F;
    projection[14] = (2.0F * farPlane * nearPlane) / (nearPlane - farPlane);

    float viewProjection[16] = {};
    MultiplyMatrices(projection, view, viewProjection);
    for (int i = 0; i < 16; ++i) {
        viewProjection_[static_cast<std::size_t>(i)] = viewProjection[i];
    }
}

void Renderer3D::End() {
    if (!initialized_) {
        return;
    }
    glUseProgram(program_);
    glUniformMatrix4fv(viewProjectionLocation_, 1, GL_FALSE, viewProjection_);
    UploadAndDraw(triangleBuffer_, triangles_, GL_TRIANGLES);
    UploadAndDraw(lineBuffer_, lines_, GL_LINES);
    glBindVertexArray(0U);
    glUseProgram(0U);
}

void Renderer3D::UploadAndDraw(const GpuBuffer& buffer, const std::vector<Vertex>& vertices,
                               unsigned int primitiveMode) {
    if (vertices.empty()) {
        return;
    }
    glBindVertexArray(buffer.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, buffer.vertexBuffer);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)),
                 vertices.data(), GL_DYNAMIC_DRAW);
    glDrawArrays(primitiveMode, 0, static_cast<GLsizei>(vertices.size()));
}

void Renderer3D::PushLine(const Vec3& from, const Vec3& to, const Color& color) {
    lines_.push_back(
        Vertex{from.x, from.y, from.z, color.red, color.green, color.blue, color.alpha});
    lines_.push_back(Vertex{to.x, to.y, to.z, color.red, color.green, color.blue, color.alpha});
}

void Renderer3D::PushTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Color& color) {
    triangles_.push_back(Vertex{a.x, a.y, a.z, color.red, color.green, color.blue, color.alpha});
    triangles_.push_back(Vertex{b.x, b.y, b.z, color.red, color.green, color.blue, color.alpha});
    triangles_.push_back(Vertex{c.x, c.y, c.z, color.red, color.green, color.blue, color.alpha});
}

void Renderer3D::DrawFilledShape(const Shape3& shape, const Transform3& transform,
                                 const Color& color) {
    switch (shape.type) {
    case Shape3Type::Sphere:
        PushSphere(shape, transform, color, true);
        return;
    case Shape3Type::Box:
        PushBox(shape, transform, color, true);
        return;
    case Shape3Type::Capsule:
        PushCapsule(shape, transform, color, true);
        return;
    case Shape3Type::ConvexHull:
        PushHull(shape, transform, color, true);
        return;
    }
}

void Renderer3D::DrawShapeOutline(const Shape3& shape, const Transform3& transform,
                                  const Color& color) {
    switch (shape.type) {
    case Shape3Type::Sphere:
        PushSphere(shape, transform, color, false);
        return;
    case Shape3Type::Box:
        PushBox(shape, transform, color, false);
        return;
    case Shape3Type::Capsule:
        PushCapsule(shape, transform, color, false);
        return;
    case Shape3Type::ConvexHull:
        PushHull(shape, transform, color, false);
        return;
    }
}

void Renderer3D::PushSphere(const Shape3& shape, const Transform3& transform, const Color& color,
                            bool filled) {
    const Real radius = shape.sphere.radius;
    if (filled) {
        for (int stack = 0; stack < kSphereStacks; ++stack) {
            const Real lat0 =
                -kPi * 0.5F + kPi * static_cast<Real>(stack) / static_cast<Real>(kSphereStacks);
            const Real lat1 =
                -kPi * 0.5F + kPi * static_cast<Real>(stack + 1) / static_cast<Real>(kSphereStacks);
            const Real cosLat0 = std::cos(lat0);
            const Real sinLat0 = std::sin(lat0);
            const Real cosLat1 = std::cos(lat1);
            const Real sinLat1 = std::sin(lat1);
            for (int slice = 0; slice < kSphereSlices; ++slice) {
                const Real lon0 =
                    kTwoPi * static_cast<Real>(slice) / static_cast<Real>(kSphereSlices);
                const Real lon1 =
                    kTwoPi * static_cast<Real>(slice + 1) / static_cast<Real>(kSphereSlices);
                const Vec3 p00 = transform.TransformPoint(Vec3{radius * cosLat0 * std::cos(lon0),
                                                               radius * sinLat0,
                                                               radius * cosLat0 * std::sin(lon0)});
                const Vec3 p01 = transform.TransformPoint(Vec3{radius * cosLat0 * std::cos(lon1),
                                                               radius * sinLat0,
                                                               radius * cosLat0 * std::sin(lon1)});
                const Vec3 p10 = transform.TransformPoint(Vec3{radius * cosLat1 * std::cos(lon0),
                                                               radius * sinLat1,
                                                               radius * cosLat1 * std::sin(lon0)});
                const Vec3 p11 = transform.TransformPoint(Vec3{radius * cosLat1 * std::cos(lon1),
                                                               radius * sinLat1,
                                                               radius * cosLat1 * std::sin(lon1)});
                PushTriangle(p00, p10, p01, color);
                PushTriangle(p10, p11, p01, color);
            }
        }
        return;
    }
    for (int plane = 0; plane < 3; ++plane) {
        for (int segment = 0; segment < kOutlineSegments; ++segment) {
            const Real a0 =
                kTwoPi * static_cast<Real>(segment) / static_cast<Real>(kOutlineSegments);
            const Real a1 =
                kTwoPi * static_cast<Real>(segment + 1) / static_cast<Real>(kOutlineSegments);
            PushLine(transform.TransformPoint(CirclePoint(radius, a0, plane)),
                     transform.TransformPoint(CirclePoint(radius, a1, plane)), color);
        }
    }
}

void Renderer3D::PushBox(const Shape3& shape, const Transform3& transform, const Color& color,
                         bool filled) {
    const Vec3 half = shape.box.halfExtents;
    Vec3 corners[8] = {};
    for (int index = 0; index < 8; ++index) {
        const Real sx = (index & 1) != 0 ? 1.0F : -1.0F;
        const Real sy = (index & 2) != 0 ? 1.0F : -1.0F;
        const Real sz = (index & 4) != 0 ? 1.0F : -1.0F;
        corners[index] = transform.TransformPoint(Vec3{sx * half.x, sy * half.y, sz * half.z});
    }
    if (filled) {
        static constexpr int kFaces[6][4] = {
            {0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5},
        };
        for (const auto& face : kFaces) {
            const Vec3& a = corners[face[0]];
            const Vec3& b = corners[face[1]];
            const Vec3& c = corners[face[2]];
            const Vec3& d = corners[face[3]];
            PushTriangle(a, b, c, color);
            PushTriangle(a, c, d, color);
        }
        return;
    }
    for (int index = 0; index < 8; ++index) {
        for (int bit = 1; bit <= 4; bit <<= 1) {
            const int other = index ^ bit;
            if (other > index) {
                PushLine(corners[index], corners[other], color);
            }
        }
    }
}

void Renderer3D::PushCapsule(const Shape3& shape, const Transform3& transform, const Color& color,
                             bool filled) {
    const Real radius = shape.capsule.radius;
    const Real halfHeight = shape.capsule.halfHeight;
    if (filled) {
        std::vector<std::pair<Real, Real>> rings;
        rings.reserve(11U);
        rings.emplace_back(-halfHeight - radius, 0.0F);
        for (int i = 1; i <= 4; ++i) {
            const Real phi = -kPi * 0.5F + (kPi * 0.5F) * static_cast<Real>(i) / 4.0F;
            rings.emplace_back(-halfHeight + radius * std::sin(phi), radius * std::cos(phi));
        }
        rings.emplace_back(halfHeight, radius);
        for (int i = 1; i <= 3; ++i) {
            const Real phi = (kPi * 0.5F) * static_cast<Real>(i) / 4.0F;
            rings.emplace_back(halfHeight + radius * std::sin(phi), radius * std::cos(phi));
        }
        rings.emplace_back(halfHeight + radius, 0.0F);

        for (std::size_t ring = 0U; ring + 1U < rings.size(); ++ring) {
            const Real y0 = rings[ring].first;
            const Real r0 = rings[ring].second;
            const Real y1 = rings[ring + 1U].first;
            const Real r1 = rings[ring + 1U].second;
            for (int slice = 0; slice < kCapsuleSlices; ++slice) {
                const Real lon0 =
                    kTwoPi * static_cast<Real>(slice) / static_cast<Real>(kCapsuleSlices);
                const Real lon1 =
                    kTwoPi * static_cast<Real>(slice + 1) / static_cast<Real>(kCapsuleSlices);
                const Vec3 p00 =
                    transform.TransformPoint(Vec3{r0 * std::cos(lon0), y0, r0 * std::sin(lon0)});
                const Vec3 p01 =
                    transform.TransformPoint(Vec3{r0 * std::cos(lon1), y0, r0 * std::sin(lon1)});
                const Vec3 p10 =
                    transform.TransformPoint(Vec3{r1 * std::cos(lon0), y1, r1 * std::sin(lon0)});
                const Vec3 p11 =
                    transform.TransformPoint(Vec3{r1 * std::cos(lon1), y1, r1 * std::sin(lon1)});
                PushTriangle(p00, p10, p01, color);
                PushTriangle(p10, p11, p01, color);
            }
        }
        return;
    }
    for (int ringIndex = 0; ringIndex < 2; ++ringIndex) {
        const Real y = ringIndex == 0 ? -halfHeight : halfHeight;
        for (int segment = 0; segment < kOutlineSegments; ++segment) {
            const Real a0 =
                kTwoPi * static_cast<Real>(segment) / static_cast<Real>(kOutlineSegments);
            const Real a1 =
                kTwoPi * static_cast<Real>(segment + 1) / static_cast<Real>(kOutlineSegments);
            PushLine(
                transform.TransformPoint(Vec3{radius * std::cos(a0), y, radius * std::sin(a0)}),
                transform.TransformPoint(Vec3{radius * std::cos(a1), y, radius * std::sin(a1)}),
                color);
        }
    }
    for (int segment = 0; segment < 4; ++segment) {
        const Real angle = kTwoPi * static_cast<Real>(segment) / 4.0F;
        const Real x = radius * std::cos(angle);
        const Real z = radius * std::sin(angle);
        PushLine(transform.TransformPoint(Vec3{x, -halfHeight, z}),
                 transform.TransformPoint(Vec3{x, halfHeight, z}), color);
    }
}

void Renderer3D::PushHull(const Shape3& shape, const Transform3& transform, const Color& color,
                          bool filled) {
    const ConvexHull& hull = shape.hull;
    Vec3 world[kMaxHullVertices];
    for (std::size_t i = 0U; i < hull.vertexCount; ++i) {
        world[i] = transform.TransformPoint(hull.vertices[i]);
    }
    if (filled) {
        for (std::size_t face = 0U; face < hull.faceCount; ++face) {
            const HullFace3& tri = hull.faces[face];
            PushTriangle(world[tri.a], world[tri.b], world[tri.c], color);
        }
        return;
    }
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;
    edges.reserve(hull.faceCount * 3U);
    const auto addEdge = [&edges](std::uint32_t a, std::uint32_t b) noexcept {
        const std::uint32_t low = a < b ? a : b;
        const std::uint32_t high = a < b ? b : a;
        for (const auto& edge : edges) {
            if (edge.first == low && edge.second == high) {
                return;
            }
        }
        edges.emplace_back(low, high);
    };
    for (std::size_t face = 0U; face < hull.faceCount; ++face) {
        const HullFace3& tri = hull.faces[face];
        addEdge(tri.a, tri.b);
        addEdge(tri.b, tri.c);
        addEdge(tri.c, tri.a);
    }
    for (const auto& edge : edges) {
        PushLine(world[edge.first], world[edge.second], color);
    }
}

void Renderer3D::DrawLine(const Vec3& from, const Vec3& to, const Color& color) {
    PushLine(from, to, color);
}

void Renderer3D::DrawCross(const Vec3& center, float size, const Color& color) {
    const Vec3 x{size, 0.0F, 0.0F};
    const Vec3 y{0.0F, size, 0.0F};
    const Vec3 z{0.0F, 0.0F, size};
    PushLine(center - x, center + x, color);
    PushLine(center - y, center + y, color);
    PushLine(center - z, center + z, color);
}

void Renderer3D::DrawArrow(const Vec3& origin, const Vec3& direction, float length,
                           const Color& color) {
    const Vec3 normalized = direction.NormalizedOrZero();
    if (normalized.LengthSquared() <= 0.0F || length <= 0.0F) {
        return;
    }
    const Vec3 tip = origin + normalized * length;
    PushLine(origin, tip, color);
    const Vec3 helper =
        std::fabs(normalized.y) < 0.9F ? Vec3{0.0F, 1.0F, 0.0F} : Vec3{1.0F, 0.0F, 0.0F};
    const Vec3 side = Cross(normalized, helper).NormalizedOrZero() * (length * 0.25F);
    const Vec3 base = tip - normalized * (length * 0.25F);
    PushLine(base + side, tip, color);
    PushLine(base - side, tip, color);
}

} // namespace vectors::sandbox
