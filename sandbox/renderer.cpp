#include "renderer.hpp"

#include <glad/gl.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace vectors::sandbox {

namespace {

constexpr int kCircleSegments = 32;
constexpr float kPiFloat = 3.14159265358979323846F;

const char* const kVertexShaderSource = R"GLSL(
#version 330 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in vec4 aColor;
uniform vec4 uView;
out vec4 vColor;
void main() {
    vec2 ndc = (aPosition - uView.xy) / uView.zw;
    gl_Position = vec4(ndc, 0.0, 1.0);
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
        std::fprintf(stderr, "shader compile failed: %.*s\n", length, log);
        glDeleteShader(shader);
        return 0U;
    }
    return shader;
}

std::vector<Vec2> CircumscribedCirclePoints(const Vec2& center, Real radius) {
    std::vector<Vec2> points(static_cast<std::size_t>(kCircleSegments));
    for (int i = 0; i < kCircleSegments; ++i) {
        const float angle =
            (static_cast<float>(i) / static_cast<float>(kCircleSegments)) * 2.0F * kPiFloat;
        points[static_cast<std::size_t>(i)] =
            Vec2{center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)};
    }
    return points;
}

std::vector<Vec2> LocalPolygonPoints(const Shape& shape) {
    std::vector<Vec2> points;
    switch (shape.type) {
    case ShapeType::Box:
        points = {
            Vec2{-shape.box.halfWidth, -shape.box.halfHeight},
            Vec2{shape.box.halfWidth, -shape.box.halfHeight},
            Vec2{shape.box.halfWidth, shape.box.halfHeight},
            Vec2{-shape.box.halfWidth, shape.box.halfHeight},
        };
        break;
    case ShapeType::ConvexPolygon:
        points.reserve(shape.polygon.vertexCount);
        for (std::size_t i = 0U; i < shape.polygon.vertexCount; ++i) {
            points.push_back(shape.polygon.vertices[i]);
        }
        break;
    case ShapeType::Circle:
        break;
    }
    return points;
}

} // namespace

Renderer::~Renderer() {
    Shutdown();
}

bool Renderer::Initialize() {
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
        std::fprintf(stderr, "shader link failed: %.*s\n", length, log);
        glDeleteProgram(program_);
        program_ = 0U;
        return false;
    }

    viewLocation_ = static_cast<unsigned int>(glGetUniformLocation(program_, "uView"));
    if (!CreateGpuBuffer(lineBuffer_) || !CreateGpuBuffer(triangleBuffer_)) {
        Shutdown();
        return false;
    }

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    initialized_ = true;
    return true;
}

void Renderer::Shutdown() noexcept {
    if (program_ != 0U) {
        glDeleteProgram(program_);
        program_ = 0U;
    }
    DestroyGpuBuffer(lineBuffer_);
    DestroyGpuBuffer(triangleBuffer_);
    initialized_ = false;
}

bool Renderer::CreateGpuBuffer(GpuBuffer& buffer) {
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
        0U, 2, GL_FLOAT, GL_FALSE, kStride,
        reinterpret_cast<const void*>(static_cast<std::uintptr_t>(kPositionOffset)));
    glEnableVertexAttribArray(1U);
    glVertexAttribPointer(1U, 4, GL_FLOAT, GL_FALSE, kStride,
                          reinterpret_cast<const void*>(static_cast<std::uintptr_t>(kColorOffset)));
    glBindVertexArray(0U);
    glBindBuffer(GL_ARRAY_BUFFER, 0U);
    return true;
}

void Renderer::DestroyGpuBuffer(GpuBuffer& buffer) noexcept {
    if (buffer.vertexBuffer != 0U) {
        glDeleteBuffers(1, &buffer.vertexBuffer);
        buffer.vertexBuffer = 0U;
    }
    if (buffer.vertexArray != 0U) {
        glDeleteVertexArrays(1, &buffer.vertexArray);
        buffer.vertexArray = 0U;
    }
}

void Renderer::Begin(const Vec2& center, float halfHeight, float aspect) {
    lines_.clear();
    triangles_.clear();
    centerX_ = center.x;
    centerY_ = center.y;
    halfHeight_ = halfHeight > 0.0001F ? halfHeight : 1.0F;
    const float safeAspect = aspect > 0.0001F ? aspect : 1.0F;
    halfWidth_ = halfHeight_ * safeAspect;
}

void Renderer::End() {
    if (!initialized_) {
        return;
    }
    glUseProgram(program_);
    glUniform4f(static_cast<int>(viewLocation_), centerX_, centerY_, halfWidth_, halfHeight_);
    UploadAndDraw(triangleBuffer_, triangles_, GL_TRIANGLES);
    UploadAndDraw(lineBuffer_, lines_, GL_LINES);
    glBindVertexArray(0U);
    glUseProgram(0U);
}

void Renderer::UploadAndDraw(const GpuBuffer& buffer, const std::vector<Vertex>& vertices,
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

void Renderer::PushLine(const Vec2& from, const Vec2& to, const Color& color) {
    lines_.push_back(Vertex{from.x, from.y, color.red, color.green, color.blue, color.alpha});
    lines_.push_back(Vertex{to.x, to.y, color.red, color.green, color.blue, color.alpha});
}

void Renderer::PushTriangle(const Vec2& a, const Vec2& b, const Vec2& c, const Color& color) {
    triangles_.push_back(Vertex{a.x, a.y, color.red, color.green, color.blue, color.alpha});
    triangles_.push_back(Vertex{b.x, b.y, color.red, color.green, color.blue, color.alpha});
    triangles_.push_back(Vertex{c.x, c.y, color.red, color.green, color.blue, color.alpha});
}

void Renderer::DrawFilledShape(const Shape& shape, const Transform2& transform,
                               const Color& color) {
    if (shape.type == ShapeType::Circle) {
        const Vec2 center = transform.Translation();
        const std::vector<Vec2> ring = CircumscribedCirclePoints(center, shape.circle.radius);
        for (std::size_t i = 0U; i < ring.size(); ++i) {
            const Vec2& a = ring[i];
            const Vec2& b = ring[(i + 1U) % ring.size()];
            PushTriangle(center, a, b, color);
        }
        return;
    }

    const std::vector<Vec2> local = LocalPolygonPoints(shape);
    if (local.size() < 3U) {
        return;
    }
    std::vector<Vec2> world;
    world.reserve(local.size());
    for (const Vec2& point : local) {
        world.push_back(transform.TransformPoint(point));
    }
    for (std::size_t i = 1U; i + 1U < world.size(); ++i) {
        PushTriangle(world[0], world[i], world[i + 1U], color);
    }
}

void Renderer::DrawShapeOutline(const Shape& shape, const Transform2& transform,
                                const Color& color) {
    if (shape.type == ShapeType::Circle) {
        const Vec2 center = transform.Translation();
        const std::vector<Vec2> ring = CircumscribedCirclePoints(center, shape.circle.radius);
        for (std::size_t i = 0U; i < ring.size(); ++i) {
            PushLine(ring[i], ring[(i + 1U) % ring.size()], color);
        }
        return;
    }

    const std::vector<Vec2> local = LocalPolygonPoints(shape);
    if (local.size() < 2U) {
        return;
    }
    for (std::size_t i = 0U; i < local.size(); ++i) {
        const Vec2 from = transform.TransformPoint(local[i]);
        const Vec2 to = transform.TransformPoint(local[(i + 1U) % local.size()]);
        PushLine(from, to, color);
    }
}

void Renderer::DrawAABB(const AABB2& aabb, const Color& color) {
    const Vec2 bottomLeft{aabb.min.x, aabb.min.y};
    const Vec2 bottomRight{aabb.max.x, aabb.min.y};
    const Vec2 topRight{aabb.max.x, aabb.max.y};
    const Vec2 topLeft{aabb.min.x, aabb.max.y};
    PushLine(bottomLeft, bottomRight, color);
    PushLine(bottomRight, topRight, color);
    PushLine(topRight, topLeft, color);
    PushLine(topLeft, bottomLeft, color);
}

void Renderer::DrawLine(const Vec2& from, const Vec2& to, const Color& color) {
    PushLine(from, to, color);
}

void Renderer::DrawCross(const Vec2& center, float size, const Color& color) {
    PushLine(Vec2{center.x - size, center.y - size}, Vec2{center.x + size, center.y + size}, color);
    PushLine(Vec2{center.x - size, center.y + size}, Vec2{center.x + size, center.y - size}, color);
}

void Renderer::DrawArrow(const Vec2& origin, const Vec2& direction, float length,
                         const Color& color) {
    const Vec2 tip{origin.x + direction.x * length, origin.y + direction.y * length};
    PushLine(origin, tip, color);
    const float headLength = length * 0.25F;
    const float headAngle = 0.5F;
    const float baseX = tip.x - direction.x * headLength;
    const float baseY = tip.y - direction.y * headLength;
    const float cosValue = std::cos(headAngle);
    const float sinValue = std::sin(headAngle);
    const Vec2 sideA{baseX + (-direction.x * cosValue + direction.y * sinValue) * headLength,
                     baseY + (-direction.y * cosValue - direction.x * sinValue) * headLength};
    const Vec2 sideB{baseX + (-direction.x * cosValue - direction.y * sinValue) * headLength,
                     baseY + (-direction.y * cosValue + direction.x * sinValue) * headLength};
    PushLine(sideA, tip, color);
    PushLine(sideB, tip, color);
}

} // namespace vectors::sandbox
