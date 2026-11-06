#include "PointCloudRenderer.h"
#include "Config.h"
#include <algorithm>

namespace
{
    const char* kVertexSrc = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
uniform vec3 uCameraPos;
uniform float uWorldHeight;
out vec3 vColor;
out float vFog;
void main()
{
    float t = clamp(aPos.y / uWorldHeight, 0.0, 1.0);
    vec3 low = vec3(0.10, 0.38, 0.10);
    vec3 high = vec3(0.65, 0.95, 0.25);
    vColor = mix(low, high, t);

    float dist = length(aPos - uCameraPos);
    vFog = exp(-dist * 0.020);
    gl_Position = uViewProj * vec4(aPos, 1.0);
    gl_PointSize = clamp(160.0 / max(dist, 0.5), 1.0, 5.0);
}
)GLSL";

    const char* kFragmentSrc = R"GLSL(
#version 330 core
in vec3 vColor;
in float vFog;
out vec4 fragColor;
void main()
{
    fragColor = vec4(vColor * vFog, 1.0);
}
)GLSL";
}

std::expected<void, std::string> PointCloudRenderer::Init()
{
    if (auto built = m_shader.Build(kVertexSrc, kFragmentSrc); !built)
        return built;
    m_uViewProj = m_shader.Uniform("uViewProj");
    m_uCameraPos = m_shader.Uniform("uCameraPos");
    m_uWorldHeight = m_shader.Uniform("uWorldHeight");
    m_mesh.Create({3}, GL_DYNAMIC_DRAW);
    m_mesh.Allocate(kCapacity);
    return {};
}

void PointCloudRenderer::Shutdown()
{
    m_mesh.Release();
}

void PointCloudRenderer::Clear()
{
    m_head = 0;
    m_count = 0;
}

void PointCloudRenderer::AddPoints(std::span<const Vec3> points)
{
    // Vec3 is three packed floats, so a run of points uploads as one block
    static_assert(sizeof(Vec3) == 3 * sizeof(float));
    while (!points.empty())
    {
        const size_t slots = static_cast<size_t>(kCapacity - m_head);
        const size_t batch = points.size() < slots ? points.size() : slots;
        m_mesh.Update(m_head, std::span<const float>(&points[0].x, batch * 3));
        m_head = (m_head + static_cast<int>(batch)) % kCapacity;
        m_count = static_cast<int>(std::min<size_t>(static_cast<size_t>(m_count) + batch, kCapacity));
        points = points.subspan(batch);
    }
}

void PointCloudRenderer::Draw(const Mat4& viewProj, const Vec3& cameraPos) const
{
    if (m_count == 0)
        return;
    m_shader.Use();
    Shader::Set(m_uViewProj, viewProj);
    Shader::Set(m_uCameraPos, cameraPos);
    Shader::Set(m_uWorldHeight, WORLD_NY * VOXEL_SIZE);
    glEnable(GL_PROGRAM_POINT_SIZE);
    m_mesh.Draw(GL_POINTS, m_count);
    glBindVertexArray(0);
    glDisable(GL_PROGRAM_POINT_SIZE);
}
