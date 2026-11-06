#pragma once
#include "GlMesh.h"
#include "Shader.h"
#include "Math.h"
#include <expected>
#include <span>
#include <string>

// Renders the raw lidar returns as an accumulating point cloud, the way
// real SLAM tooling visualizes a scan. Points live in a fixed-capacity GPU
// ring buffer: new returns overwrite the oldest ones, uploads happen only
// for the ranges written this frame. Color comes from a height palette in
// the shader; point size attenuates with distance.
class PointCloudRenderer
{
public:
    [[nodiscard]] std::expected<void, std::string> Init();
    void Shutdown();

    void AddPoints(std::span<const Vec3> points);
    void Clear();

    void Draw(const Mat4& viewProj, const Vec3& cameraPos) const;

    [[nodiscard]] int PointCount() const { return m_count; }

private:
    static constexpr int kCapacity = 400000;

    Shader m_shader;
    GLint m_uViewProj = -1, m_uCameraPos = -1, m_uWorldHeight = -1;
    GlMesh m_mesh;
    int m_head = 0;   // next write slot in the ring
    int m_count = 0;  // valid points, up to kCapacity
};
