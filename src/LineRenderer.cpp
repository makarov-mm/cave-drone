#include "LineRenderer.h"

namespace
{
    const char* kVertexSrc = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;
uniform mat4 uViewProj;
out vec3 vColor;
void main()
{
    vColor = aColor;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

    const char* kFragmentSrc = R"GLSL(
#version 330 core
in vec3 vColor;
out vec4 fragColor;
void main()
{
    fragColor = vec4(vColor, 1.0);
}
)GLSL";
}

std::expected<void, std::string> LineRenderer::Init()
{
    if (auto built = m_shader.Build(kVertexSrc, kFragmentSrc); !built)
        return built;
    m_uViewProj = m_shader.Uniform("uViewProj");
    m_mesh.Create({3, 3}, GL_DYNAMIC_DRAW);
    return {};
}

void LineRenderer::Shutdown()
{
    m_mesh.Release();
}

void LineRenderer::Begin()
{
    m_verts.clear();
}

void LineRenderer::AddLine(const Vec3& a, const Vec3& b, const Vec3& color)
{
    const float data[] = {
        a.x, a.y, a.z, color.x, color.y, color.z,
        b.x, b.y, b.z, color.x, color.y, color.z};
    m_verts.insert(m_verts.end(), data, data + 12);
}

void LineRenderer::AddPolyline(std::span<const Vec3> points, const Vec3& color)
{
    for (size_t i = 0; i + 1 < points.size(); ++i)
        AddLine(points[i], points[i + 1], color);
}

void LineRenderer::Draw(const Mat4& viewProj)
{
    if (m_verts.empty())
        return;
    m_shader.Use();
    Shader::Set(m_uViewProj, viewProj);
    m_mesh.Upload(m_verts);
    m_mesh.Draw(GL_LINES);
    glBindVertexArray(0);
}
