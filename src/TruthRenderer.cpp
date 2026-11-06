#include "TruthRenderer.h"
#include "Meshing.h"
#include "Config.h"
#include <array>

namespace
{
    const char* kVertexSrc = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
uniform mat4 uViewProj;
out vec3 vNormal;
out vec2 vUv;
out vec3 vWorldPos;
void main()
{
    vNormal = aNormal;
    vUv = aUv;
    vWorldPos = aPos;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

    const char* kFragmentSrc = R"GLSL(
#version 330 core
in vec3 vNormal;
in vec2 vUv;
in vec3 vWorldPos;
uniform vec3 uLightPos;
out vec4 fragColor;

// Cheap value noise for rock albedo variation
float hash(vec3 p)
{
    return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453);
}

void main()
{
    // Rock albedo with per-voxel brightness variation
    float tint = 0.75 + 0.5 * hash(floor(vWorldPos * 2.01));
    vec3 albedo = vec3(0.42, 0.38, 0.33) * tint;

    // Headlight: point light at the drone with quadratic falloff
    vec3 toLight = uLightPos - vWorldPos;
    float dist = length(toLight);
    vec3 lightDir = toLight / max(dist, 1e-4);
    float diffuse = max(dot(vNormal, lightDir), 0.0);
    float attenuation = 14.0 / (1.0 + 0.6 * dist * dist);
    float lighting = diffuse * attenuation + 0.006;

    // Subtle voxel seams so scale reads on flat rock; fract restores the
    // per-voxel pattern on greedy-merged quads
    float b = 0.03;
    vec2 f = fract(vUv);
    float edge = (f.x < b || f.x > 1.0 - b || f.y < b || f.y > 1.0 - b) ? 0.85 : 1.0;

    vec3 color = albedo * lighting * edge;
    // Filmic-ish rolloff keeps the near rock from blowing out
    color = color / (color + vec3(1.0));
    fragColor = vec4(color, 1.0);
}
)GLSL";
}

std::expected<void, std::string> TruthRenderer::Init()
{
    if (auto built = m_shader.Build(kVertexSrc, kFragmentSrc); !built)
        return built;
    m_uViewProj = m_shader.Uniform("uViewProj");
    m_uLightPos = m_shader.Uniform("uLightPos");
    return {};
}

void TruthRenderer::Shutdown()
{
    m_meshes.clear();
}

void TruthRenderer::Build(const World& world)
{
    m_meshes.clear();

    constexpr int cxCount = (WORLD_NX + CHUNK_SIZE - 1) / CHUNK_SIZE;
    constexpr int cyCount = (WORLD_NY + CHUNK_SIZE - 1) / CHUNK_SIZE;
    constexpr int czCount = (WORLD_NZ + CHUNK_SIZE - 1) / CHUNK_SIZE;
    constexpr float chunkWorldSize = CHUNK_SIZE * VOXEL_SIZE;

    std::vector<float> verts;
    std::array<uint8_t, PADDED_CELLS> padded{};
    for (int cy = 0; cy < cyCount; ++cy)
        for (int cz = 0; cz < czCount; ++cz)
            for (int cx = 0; cx < cxCount; ++cx)
            {
                verts.clear();
                for (int y = -1; y <= CHUNK_SIZE; ++y)
                    for (int z = -1; z <= CHUNK_SIZE; ++z)
                        for (int x = -1; x <= CHUNK_SIZE; ++x)
                            padded[static_cast<size_t>(PaddedIndex(x, y, z))] = world.IsSolid(
                                cx * CHUNK_SIZE + x,
                                cy * CHUNK_SIZE + y,
                                cz * CHUNK_SIZE + z) ? 1 : 0;

                const Vec3 origin{cx * chunkWorldSize, cy * chunkWorldSize, cz * chunkWorldSize};
                GreedyMeshChunk(padded, origin, verts);
                if (verts.empty())
                    continue;

                ChunkMesh& chunk = m_meshes.emplace_back();
                chunk.mesh.Create({3, 3, 2}, GL_STATIC_DRAW);
                chunk.mesh.Upload(verts);
                chunk.aabbMin = origin;
                chunk.aabbMax = origin + Vec3{chunkWorldSize, chunkWorldSize, chunkWorldSize};
            }
}

void TruthRenderer::Draw(const Mat4& viewProj, const Vec3& lightPos) const
{
    m_shader.Use();
    Shader::Set(m_uViewProj, viewProj);
    Shader::Set(m_uLightPos, lightPos);

    const Frustum frustum = Frustum::FromViewProj(viewProj);
    glEnable(GL_CULL_FACE);
    for (const ChunkMesh& chunk : m_meshes)
        if (frustum.IntersectsAabb(chunk.aabbMin, chunk.aabbMax))
            chunk.mesh.Draw(GL_TRIANGLES);
    glDisable(GL_CULL_FACE);
    glBindVertexArray(0);
}
