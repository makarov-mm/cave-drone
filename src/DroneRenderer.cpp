#include "DroneRenderer.h"

namespace
{
    const char* kVertexSrc = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;
uniform mat4 uMvp;
out vec3 vColor;
void main()
{
    vColor = aColor;
    gl_Position = uMvp * vec4(aPos, 1.0);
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

    Mat4 RotationY(float angle)
    {
        Mat4 r = Mat4::Identity();
        float c = std::cos(angle), s = std::sin(angle);
        r.m[0] = c;  r.m[8] = s;
        r.m[2] = -s; r.m[10] = c;
        return r;
    }
}

void DroneRenderer::AddBox(std::vector<float>& verts, const Vec3& center,
                           const Vec3& halfExtents, const Vec3& color)
{
    const Vec3 c = center;
    const Vec3 h = halfExtents;
    const float shades[6] = {0.80f, 0.80f, 1.00f, 0.55f, 0.70f, 0.70f};
    static const float corners[6][4][3] = {
        {{1,-1,-1},{1,1,-1},{1,1,1},{1,-1,1}},
        {{-1,-1,-1},{-1,-1,1},{-1,1,1},{-1,1,-1}},
        {{-1,1,-1},{1,1,-1},{1,1,1},{-1,1,1}},
        {{-1,-1,-1},{-1,-1,1},{1,-1,1},{1,-1,-1}},
        {{-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1}},
        {{-1,-1,-1},{-1,1,-1},{1,1,-1},{1,-1,-1}}};
    static const int tris[6] = {0, 1, 2, 0, 2, 3};

    for (int face = 0; face < 6; ++face)
    {
        Vec3 shaded = color * shades[face];
        for (int i = 0; i < 6; ++i)
        {
            const float* p = corners[face][tris[i]];
            verts.push_back(c.x + p[0] * h.x);
            verts.push_back(c.y + p[1] * h.y);
            verts.push_back(c.z + p[2] * h.z);
            verts.push_back(shaded.x);
            verts.push_back(shaded.y);
            verts.push_back(shaded.z);
        }
    }
}

std::expected<void, std::string> DroneRenderer::Init()
{
    if (auto built = m_shader.Build(kVertexSrc, kFragmentSrc); !built)
        return built;
    m_uMvp = m_shader.Uniform("uMvp");

    // Body: central block, canopy, four diagonal arms, motor pods
    std::vector<float> body;
    const Vec3 dark{0.16f, 0.17f, 0.19f};
    const Vec3 accent{0.85f, 0.45f, 0.10f};
    AddBox(body, {0.0f, 0.0f, 0.0f}, {0.14f, 0.05f, 0.20f}, dark);
    AddBox(body, {0.0f, 0.06f, 0.05f}, {0.08f, 0.035f, 0.10f}, accent);
    const float armX[4] = {0.30f, -0.30f, 0.30f, -0.30f};
    const float armZ[4] = {0.30f, 0.30f, -0.30f, -0.30f};
    for (int i = 0; i < 4; ++i)
    {
        Vec3 tip{armX[i], 0.0f, armZ[i]};
        AddBox(body, tip * 0.5f, {0.19f, 0.018f, 0.05f}, dark); // rough arm
        AddBox(body, {tip.x, 0.03f, tip.z}, {0.045f, 0.045f, 0.045f}, dark); // motor pod
    }
    m_body.Create({3, 3}, GL_STATIC_DRAW);
    m_body.Upload(body);

    // Two-blade prop, drawn once per motor with its own spin
    std::vector<float> prop;
    const Vec3 blade{0.75f, 0.75f, 0.78f};
    AddBox(prop, {0.10f, 0.0f, 0.0f}, {0.10f, 0.004f, 0.022f}, blade);
    AddBox(prop, {-0.10f, 0.0f, 0.0f}, {0.10f, 0.004f, 0.022f}, blade);
    m_prop.Create({3, 3}, GL_STATIC_DRAW);
    m_prop.Upload(prop);

    return {};
}

void DroneRenderer::Shutdown()
{
    m_body.Release();
    m_prop.Release();
}

void DroneRenderer::Draw(const Mat4& viewProj, const Drone& drone) const
{
    Mat4 model = Mat4::Translation(drone.Position()) * drone.Orientation().ToMat4();

    m_shader.Use();
    Shader::Set(m_uMvp, viewProj * model);
    m_body.Draw(GL_TRIANGLES);

    const float armX[4] = {0.30f, -0.30f, 0.30f, -0.30f};
    const float armZ[4] = {0.30f, 0.30f, -0.30f, -0.30f};
    for (int i = 0; i < 4; ++i)
    {
        float dir = (i == 0 || i == 3) ? 1.0f : -1.0f;
        Mat4 local = Mat4::Translation({armX[i], 0.085f, armZ[i]}) *
                     RotationY(drone.RotorAngle() * 9.0f * dir + static_cast<float>(i) * 1.3f);
        Shader::Set(m_uMvp, viewProj * model * local);
        m_prop.Draw(GL_TRIANGLES);
    }
    glBindVertexArray(0);
}
