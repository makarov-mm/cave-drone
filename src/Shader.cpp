#include "Shader.h"
#include <format>

Shader::~Shader()
{
    if (m_program != 0 && glDeleteProgram != nullptr)
        glDeleteProgram(m_program);
}

std::expected<GLuint, std::string> Shader::Compile(GLenum type, const char* src)
{
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &src, nullptr);
    glCompileShader(shader);
    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (ok != 0)
        return shader;
    char log[2048] = {};
    glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
    glDeleteShader(shader);
    return std::unexpected(std::format("{} shader compile error:\n{}",
                                       type == GL_VERTEX_SHADER ? "vertex" : "fragment", log));
}

std::expected<void, std::string> Shader::Build(const char* vertexSrc, const char* fragmentSrc)
{
    auto vs = Compile(GL_VERTEX_SHADER, vertexSrc);
    if (!vs)
        return std::unexpected(vs.error());
    auto fs = Compile(GL_FRAGMENT_SHADER, fragmentSrc);
    if (!fs)
    {
        glDeleteShader(*vs);
        return std::unexpected(fs.error());
    }

    m_program = glCreateProgram();
    glAttachShader(m_program, *vs);
    glAttachShader(m_program, *fs);
    glLinkProgram(m_program);
    glDeleteShader(*vs);
    glDeleteShader(*fs);

    GLint ok = 0;
    glGetProgramiv(m_program, GL_LINK_STATUS, &ok);
    if (ok == 0)
    {
        char log[2048] = {};
        glGetProgramInfoLog(m_program, sizeof(log), nullptr, log);
        return std::unexpected(std::format("shader link error:\n{}", log));
    }
    return {};
}

void Shader::Use() const
{
    glUseProgram(m_program);
}

GLint Shader::Uniform(const char* name) const
{
    return glGetUniformLocation(m_program, name);
}
