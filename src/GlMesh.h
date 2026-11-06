#pragma once
#include "GlLoader.h"
#include <initializer_list>
#include <span>
#include <utility>

// One vertex array with one interleaved float vertex buffer. Owns the GL
// objects (move-only); every renderer builds its geometry through it.
class GlMesh
{
public:
    GlMesh() = default;
    ~GlMesh() { Release(); }
    GlMesh(const GlMesh&) = delete;
    GlMesh& operator=(const GlMesh&) = delete;
    GlMesh(GlMesh&& other) noexcept { *this = std::move(other); }
    GlMesh& operator=(GlMesh&& other) noexcept
    {
        if (this != &other)
        {
            Release();
            m_vao = std::exchange(other.m_vao, 0);
            m_vbo = std::exchange(other.m_vbo, 0);
            m_floatsPerVertex = other.m_floatsPerVertex;
            m_usage = other.m_usage;
            m_vertexCount = other.m_vertexCount;
        }
        return *this;
    }

    // Creates the objects and declares consecutive float attributes with
    // the given component counts (locations 0, 1, ...)
    void Create(std::initializer_list<int> attributeSizes, GLenum usage)
    {
        Release();
        m_usage = usage;
        m_floatsPerVertex = 0;
        for (int size : attributeSizes)
            m_floatsPerVertex += size;
        glGenVertexArrays(1, &m_vao);
        glGenBuffers(1, &m_vbo);
        glBindVertexArray(m_vao);
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        const GLsizei stride = static_cast<GLsizei>(m_floatsPerVertex * sizeof(float));
        GLuint location = 0;
        size_t offset = 0;
        for (int size : attributeSizes)
        {
            glEnableVertexAttribArray(location);
            glVertexAttribPointer(location, size, GL_FLOAT, GL_FALSE, stride,
                                  reinterpret_cast<const void*>(offset));
            ++location;
            offset += static_cast<size_t>(size) * sizeof(float);
        }
        glBindVertexArray(0);
    }

    // Replaces the whole buffer
    void Upload(std::span<const float> vertices)
    {
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices.size_bytes()),
                     vertices.data(), m_usage);
        m_vertexCount = static_cast<int>(vertices.size() / static_cast<size_t>(m_floatsPerVertex));
    }

    // Reserves room for `vertexCapacity` vertices without filling it
    void Allocate(int vertexCapacity)
    {
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        glBufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(vertexCapacity) * m_floatsPerVertex * sizeof(float),
                     nullptr, m_usage);
        m_vertexCount = 0;
    }

    // Overwrites vertices starting at `firstVertex` inside an allocated buffer
    void Update(int firstVertex, std::span<const float> vertices) const
    {
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        glBufferSubData(GL_ARRAY_BUFFER,
                        static_cast<GLintptr>(firstVertex) * m_floatsPerVertex * sizeof(float),
                        static_cast<GLsizeiptr>(vertices.size_bytes()), vertices.data());
    }

    void Draw(GLenum mode) const { Draw(mode, m_vertexCount); }
    void Draw(GLenum mode, int vertexCount) const
    {
        if (vertexCount <= 0)
            return;
        glBindVertexArray(m_vao);
        glDrawArrays(mode, 0, vertexCount);
    }

    void Release()
    {
        if (m_vbo != 0 && glDeleteBuffers != nullptr)
            glDeleteBuffers(1, &m_vbo);
        if (m_vao != 0 && glDeleteVertexArrays != nullptr)
            glDeleteVertexArrays(1, &m_vao);
        m_vao = m_vbo = 0;
        m_vertexCount = 0;
    }

    [[nodiscard]] int VertexCount() const { return m_vertexCount; }
    [[nodiscard]] bool Empty() const { return m_vertexCount == 0; }

private:
    GLuint m_vao = 0;
    GLuint m_vbo = 0;
    int m_floatsPerVertex = 0;
    GLenum m_usage = GL_STATIC_DRAW;
    int m_vertexCount = 0;
};
