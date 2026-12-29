#pragma once

#include "vectors/collision/shapes.hpp"
#include "vectors/math/aabb2.hpp"
#include "vectors/math/transform2.hpp"
#include "vectors/math/vec2.hpp"

#include <cstddef>
#include <vector>

namespace vectors::sandbox {

struct Color {
    float red = 1.0F;
    float green = 1.0F;
    float blue = 1.0F;
    float alpha = 1.0F;
};

/// Minimal batched 2D debug renderer for the sandbox (OpenGL 3.3 Core).
///
/// Geometry is uploaded as a dynamic vertex buffer each frame and drawn with a
/// single orthographic shader. Only the sandbox uses this type; the physics core
/// has no rendering dependency.
class Renderer {
public:
    Renderer() = default;
    ~Renderer();

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    /// Creates the shader program and vertex buffers. Requires a current OpenGL context.
    [[nodiscard]] bool Initialize();

    void Shutdown() noexcept;

    /// Starts a frame. `halfHeight` covers the visible world half-height and
    /// `aspect` is framebuffer width / height.
    void Begin(const Vec2& center, float halfHeight, float aspect);

    /// Flushes accumulated triangles and lines to the current framebuffer.
    void End();

    void DrawFilledShape(const Shape& shape, const Transform2& transform, const Color& color);
    void DrawShapeOutline(const Shape& shape, const Transform2& transform, const Color& color);
    void DrawAABB(const AABB2& aabb, const Color& color);
    void DrawLine(const Vec2& from, const Vec2& to, const Color& color);
    void DrawCross(const Vec2& center, float size, const Color& color);
    void DrawArrow(const Vec2& origin, const Vec2& direction, float length, const Color& color);

private:
    struct Vertex {
        float x = 0.0F;
        float y = 0.0F;
        float red = 0.0F;
        float green = 0.0F;
        float blue = 0.0F;
        float alpha = 0.0F;
    };

    struct GpuBuffer {
        unsigned int vertexArray = 0U;
        unsigned int vertexBuffer = 0U;
    };

    void PushLine(const Vec2& from, const Vec2& to, const Color& color);
    void PushTriangle(const Vec2& a, const Vec2& b, const Vec2& c, const Color& color);
    bool CreateGpuBuffer(GpuBuffer& buffer);
    static void UploadAndDraw(const GpuBuffer& buffer, const std::vector<Vertex>& vertices,
                              unsigned int primitiveMode);
    static void DestroyGpuBuffer(GpuBuffer& buffer) noexcept;

    unsigned int program_ = 0U;
    unsigned int viewLocation_ = 0U;
    GpuBuffer lineBuffer_{};
    GpuBuffer triangleBuffer_{};
    std::vector<Vertex> lines_;
    std::vector<Vertex> triangles_;
    float centerX_ = 0.0F;
    float centerY_ = 0.0F;
    float halfWidth_ = 1.0F;
    float halfHeight_ = 1.0F;
    bool initialized_ = false;
};

} // namespace vectors::sandbox
