#include "VoxelRenderer.h"
#include "Config.h"
#include <cmath>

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
uniform vec3 uCameraPos;
uniform float uWorldMinY;
uniform float uWorldHeight;
uniform float uFogDensity;
uniform float uTime;
uniform vec3 uPulseOrigin;
uniform float uChunkGlow;
uniform float uEffects;
out vec4 fragColor;
void main()
{
    // Height gradient between two greens, like a lidar point-cloud palette
    float t = clamp((vWorldPos.y - uWorldMinY) / uWorldHeight, 0.0, 1.0);
    vec3 low = vec3(0.10, 0.34, 0.08);
    vec3 high = vec3(0.55, 0.85, 0.20);
    vec3 base = mix(low, high, t);

    // Face shading: ceilings dark, floors bright
    float shade = 0.62 + 0.38 * clamp(vNormal.y * 0.5 + 0.5, 0.0, 1.0);
    shade *= 0.85 + 0.15 * abs(vNormal.x);

    // Per-voxel grid edges; uv is in voxel units so fract restores the
    // grid on greedy-merged quads
    float b = 0.055;
    vec2 f = fract(vUv);
    float edge = (f.x < b || f.x > 1.0 - b || f.y < b || f.y > 1.0 - b) ? 0.45 : 1.0;

    // Exponential distance fog into cave darkness
    float dist = length(vWorldPos - uCameraPos);
    float fog = exp(-dist * uFogDensity);

    vec3 color = base * shade * edge;

    // Holographic rim: surfaces seen at a grazing angle glow at the edges
    vec3 viewDir = (uCameraPos - vWorldPos) / max(dist, 1e-4);
    float rim = pow(1.0 - abs(dot(vNormal, viewDir)), 2.5);
    color += vec3(0.15, 0.75, 0.45) * rim * 0.5 * uEffects;

    // Lidar scan pulse: a spherical wave expanding from the focused drone
    // every few seconds, fading toward the end of each cycle
    float cyclePos = fract(uTime / 3.5);
    float pulseRadius = cyclePos * 34.0;
    float pulseDist = length(vWorldPos - uPulseOrigin);
    float band = exp(-abs(pulseDist - pulseRadius) * 1.4);
    float pulseFade = 1.0 - cyclePos;
    color += vec3(0.20, 1.00, 0.55) * band * pulseFade * 0.55 * uEffects;

    // Freshly rebuilt chunks glow and cool down: the map looks alive where
    // the sensors are currently writing
    color += vec3(0.55, 1.00, 0.65) * uChunkGlow * 0.35 * uEffects;

    vec3 fogColor = vec3(0.01, 0.02, 0.01);
    fragColor = vec4(mix(fogColor, color, fog), 1.0);
}
)GLSL";
}

std::expected<void, std::string> VoxelRenderer::Init()
{
    if (auto built = m_shader.Build(kVertexSrc, kFragmentSrc); !built)
        return built;
    m_uniforms = {
        .viewProj = m_shader.Uniform("uViewProj"),
        .cameraPos = m_shader.Uniform("uCameraPos"),
        .worldMinY = m_shader.Uniform("uWorldMinY"),
        .worldHeight = m_shader.Uniform("uWorldHeight"),
        .fogDensity = m_shader.Uniform("uFogDensity"),
        .time = m_shader.Uniform("uTime"),
        .pulseOrigin = m_shader.Uniform("uPulseOrigin"),
        .chunkGlow = m_shader.Uniform("uChunkGlow"),
        .effects = m_shader.Uniform("uEffects"),
    };
    m_vertices.reserve(16384);
    return {};
}

void VoxelRenderer::Shutdown()
{
    m_meshes.clear();
}

void VoxelRenderer::RebuildChunk(const VoxelMap& map, const VoxelMap::Chunk& chunk, uint64_t key, double now)
{
    const int ox = chunk.cx * CHUNK_SIZE;
    const int oy = chunk.cy * CHUNK_SIZE;
    const int oz = chunk.cz * CHUNK_SIZE;

    // Padded occupancy: chunk interior read directly, the one-cell border
    // ring resolved through the map so faces on chunk boundaries cull right
    for (int y = -1; y <= CHUNK_SIZE; ++y)
        for (int z = -1; z <= CHUNK_SIZE; ++z)
            for (int x = -1; x <= CHUNK_SIZE; ++x)
            {
                const bool interior = x >= 0 && x < CHUNK_SIZE &&
                                      y >= 0 && y < CHUNK_SIZE &&
                                      z >= 0 && z < CHUNK_SIZE;
                const CellState state = interior
                    ? VoxelMap::Classify(chunk.cells[(y * CHUNK_SIZE + z) * CHUNK_SIZE + x])
                    : map.Get(ox + x, oy + y, oz + z);
                m_padded[static_cast<size_t>(PaddedIndex(x, y, z))] = state == CellState::Occupied ? 1 : 0;
            }

    m_vertices.clear();
    const Vec3 origin{static_cast<float>(ox) * VOXEL_SIZE, static_cast<float>(oy) * VOXEL_SIZE,
                      static_cast<float>(oz) * VOXEL_SIZE};
    GreedyMeshChunk(m_padded, origin, m_vertices);

    auto it = m_meshes.find(key);
    if (m_vertices.empty())
    {
        if (it != m_meshes.end())
            m_meshes.erase(it);
        return;
    }

    if (it == m_meshes.end())
    {
        it = m_meshes.try_emplace(key).first;
        ChunkMesh& fresh = it->second;
        fresh.mesh.Create({3, 3, 2}, GL_STATIC_DRAW);
        fresh.cx = chunk.cx;
        fresh.cy = chunk.cy;
        fresh.cz = chunk.cz;
    }
    it->second.mesh.Upload(m_vertices);
    it->second.rebuiltAt = now;
}

void VoxelRenderer::UpdateMeshes(VoxelMap& map, int budget, double now)
{
    auto& dirty = map.DirtyChunks();
    auto it = dirty.begin();
    while (it != dirty.end() && budget > 0)
    {
        const uint64_t key = *it;
        if (auto chunkIt = map.Chunks().find(key); chunkIt != map.Chunks().end())
        {
            RebuildChunk(map, *chunkIt->second, key, now);
            --budget;
        }
        it = dirty.erase(it);
    }
}

void VoxelRenderer::Draw(const Mat4& viewProj, const Vec3& cameraPos, float fogDensity,
                         double now, const Vec3& pulseOrigin, float effectStrength) const
{
    m_shader.Use();
    Shader::Set(m_uniforms.viewProj, viewProj);
    Shader::Set(m_uniforms.cameraPos, cameraPos);
    Shader::Set(m_uniforms.worldMinY, 0.0f);
    Shader::Set(m_uniforms.worldHeight, WORLD_NY * VOXEL_SIZE);
    Shader::Set(m_uniforms.fogDensity, fogDensity);
    Shader::Set(m_uniforms.time, static_cast<float>(now));
    Shader::Set(m_uniforms.pulseOrigin, pulseOrigin);
    Shader::Set(m_uniforms.effects, effectStrength);

    // Frustum culling: skip chunks entirely outside the view volume. Back
    // faces (the outside of the voxel shell) are culled by the GPU.
    const Frustum frustum = Frustum::FromViewProj(viewProj);
    constexpr float chunkWorldSize = CHUNK_SIZE * VOXEL_SIZE;

    glEnable(GL_CULL_FACE);
    m_drawnChunks = 0;
    for (const auto& [key, chunk] : m_meshes)
    {
        const Vec3 mn{chunk.cx * chunkWorldSize, chunk.cy * chunkWorldSize, chunk.cz * chunkWorldSize};
        const Vec3 mx = mn + Vec3{chunkWorldSize, chunkWorldSize, chunkWorldSize};
        if (!frustum.IntersectsAabb(mn, mx))
            continue;
        Shader::Set(m_uniforms.chunkGlow, static_cast<float>(std::exp(-(now - chunk.rebuiltAt) / 1.5)));
        chunk.mesh.Draw(GL_TRIANGLES);
        ++m_drawnChunks;
    }
    glDisable(GL_CULL_FACE);
    glBindVertexArray(0);
}

bool VoxelRenderer::ComputeBounds(Vec3& outMin, Vec3& outMax) const
{
    if (m_meshes.empty())
        return false;
    constexpr float s = CHUNK_SIZE * VOXEL_SIZE;
    bool first = true;
    for (const auto& [key, chunk] : m_meshes)
    {
        const Vec3 mn{chunk.cx * s, chunk.cy * s, chunk.cz * s};
        const Vec3 mx = mn + Vec3{s, s, s};
        if (first)
        {
            outMin = mn;
            outMax = mx;
            first = false;
            continue;
        }
        outMin = Min(outMin, mn);
        outMax = Max(outMax, mx);
    }
    return true;
}
