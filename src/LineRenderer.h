#pragma once
#include "GlMesh.h"
#include "Shader.h"
#include "Math.h"
#include <expected>
#include <span>
#include <string>
#include <vector>

// Immediate-style colored line renderer (dynamic VBO, rebuilt per frame).
// Used for the planned path and the traveled trail.
class LineRenderer
{
public:
    [[nodiscard]] std::expected<void, std::string> Init();
    void Shutdown();

    void Begin();
    void AddLine(const Vec3& a, const Vec3& b, const Vec3& color);
    void AddPolyline(std::span<const Vec3> points, const Vec3& color);
    void Draw(const Mat4& viewProj);

private:
    Shader m_shader;
    GLint m_uViewProj = -1;
    GlMesh m_mesh;
    std::vector<float> m_verts;
};
