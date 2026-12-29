#pragma once

#include "renderer.hpp"

#include "vectors/collision/shapes3d.hpp"
#include "vectors/math/transform3.hpp"
#include "vectors/math/vec3.hpp"

#include <cstddef>
#include <vector>

namespace vectors::sandbox {

/// Orbit camera for the 3D sandbox. `yaw` and `pitch` are radians around the
/// target; `distance` is the eye-target distance in meters.
struct OrbitCamera3 {
    Vec3 target{};
    float distance = 12.0F;
    float yaw = 0.7F;
    float pitch = 0.45F;
    float fovY = 0.9F;
};

/// Batched 3D debug renderer for the sandbox (OpenGL 3.3 Core).
///
/// Geometry is uploaded as a dynamic vertex buffer each frame and drawn with a
/// single perspective shader. Filled shapes use translucent alpha; lines and
/// wireframes are drawn on top without depth testing so debug geometry stays
/// visible through bodies. Only the sandbox uses this type; the physics core
/// has no rendering dependency.
class Renderer3D {
public:
    Renderer3D() = default;
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    /// Creates the shader program and vertex buffers. Requires a current OpenGL context.
    [[nodiscard]] bool Initialize();

    void Shutdown() noexcept;

    /// Starts a frame. `aspect` is framebuffer width / height.
    void Begin(const OrbitCamera3& camera, float aspect);

    /// Flushes accumulated triangles and lines to the current framebuffer.
    void End();

    void DrawFilledShape(const Shape3& shape, const Transform3& transform, const Color& color);
    void DrawShapeOutline(const Shape3& shape, const Transform3& transform, const Color& color);
    void DrawLine(const Vec3& from, const Vec3& to, const Color& color);
    void DrawCross(const Vec3& center, float size, const Color& color);
    void DrawArrow(const Vec3& origin, const Vec3& direction, float length, const Color& color);

private:
    struct Vertex {
        float x = 0.0F;
        float y = 0.0F;
        float z = 0.0F;
        float red = 0.0F;
        float green = 0.0F;
        float blue = 0.0F;
        float alpha = 0.0F;
    };

    struct GpuBuffer {
        unsigned int vertexArray = 0U;
        unsigned int vertexBuffer = 0U;
    };

    void PushLine(const Vec3& from, const Vec3& to, const Color& color);
    void PushTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Color& color);
    void PushSphere(const Shape3& shape, const Transform3& transform, const Color& color,
                    bool filled);
    void PushBox(const Shape3& shape, const Transform3& transform, const Color& color, bool filled);
    void PushCapsule(const Shape3& shape, const Transform3& transform, const Color& color,
                     bool filled);
    void PushHull(const Shape3& shape, const Transform3& transform, const Color& color,
                  bool filled);
    bool CreateGpuBuffer(GpuBuffer& buffer);
    static void UploadAndDraw(const GpuBuffer& buffer, const std::vector<Vertex>& vertices,
                              unsigned int primitiveMode);
    static void DestroyGpuBuffer(GpuBuffer& buffer) noexcept;

    unsigned int program_ = 0U;
    int viewProjectionLocation_ = -1;
    float viewProjection_[16] = {};
    GpuBuffer lineBuffer_{};
    GpuBuffer triangleBuffer_{};
    std::vector<Vertex> lines_;
    std::vector<Vertex> triangles_;
    bool initialized_ = false;
};

} // namespace vectors::sandbox
