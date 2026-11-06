#pragma once
#include "GlLoader.h"
#include "Math.h"
#include <expected>
#include <string>

// A linked vertex + fragment program. Uniforms are addressed by location:
// renderers resolve the locations they need once after Build, instead of
// hashing the name on every call.
class Shader
{
public:
    Shader() = default;
    ~Shader();
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    [[nodiscard]] std::expected<void, std::string> Build(const char* vertexSrc,
                                                          const char* fragmentSrc);
    void Use() const;

    [[nodiscard]] GLint Uniform(const char* name) const;
    static void Set(GLint location, const Mat4& value) { glUniformMatrix4fv(location, 1, GL_FALSE, value.m); }
    static void Set(GLint location, const Vec3& value) { glUniform3f(location, value.x, value.y, value.z); }
    static void Set(GLint location, float value) { glUniform1f(location, value); }

private:
    GLuint m_program = 0;

    [[nodiscard]] static std::expected<GLuint, std::string> Compile(GLenum type, const char* src);
};
