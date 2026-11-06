#pragma once
#include "GlMesh.h"
#include "Shader.h"
#include "Drone.h"
#include "Math.h"
#include <expected>
#include <string>
#include <vector>

// Procedural drone mesh: a central body, four arms and four two-blade
// props that spin according to the physics thrust demand.
class DroneRenderer
{
public:
    [[nodiscard]] std::expected<void, std::string> Init();
    void Shutdown();
    void Draw(const Mat4& viewProj, const Drone& drone) const;

private:
    Shader m_shader;
    GLint m_uMvp = -1;
    GlMesh m_body;
    GlMesh m_prop;

    static void AddBox(std::vector<float>& verts, const Vec3& center,
                       const Vec3& halfExtents, const Vec3& color);
};
