#pragma once
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#include <cstddef>
#include <expected>
#include <string>

typedef char GLchar;
typedef ptrdiff_t GLsizeiptr;
typedef ptrdiff_t GLintptr;

#define GL_ARRAY_BUFFER      0x8892
#define GL_STATIC_DRAW       0x88E4
#define GL_DYNAMIC_DRAW      0x88E8
#define GL_FRAGMENT_SHADER   0x8B30
#define GL_VERTEX_SHADER     0x8B31
#define GL_COMPILE_STATUS    0x8B81
#define GL_LINK_STATUS       0x8B82
#define GL_INFO_LOG_LENGTH   0x8B84
#define GL_PROGRAM_POINT_SIZE 0x8642

// Every OpenGL 2.0+ entry point the renderers use, listed once: the same
// table declares the pointers here, defines them and loads them by name in
// GlLoader.cpp. X(return type, name, parameter list)
#define CAVE_GL_FUNCTIONS(X) \
    X(GLuint, glCreateShader, (GLenum type)) \
    X(void,   glShaderSource, (GLuint shader, GLsizei count, const GLchar* const* strings, const GLint* lengths)) \
    X(void,   glCompileShader, (GLuint shader)) \
    X(void,   glGetShaderiv, (GLuint shader, GLenum pname, GLint* params)) \
    X(void,   glGetShaderInfoLog, (GLuint shader, GLsizei maxLen, GLsizei* length, GLchar* infoLog)) \
    X(void,   glDeleteShader, (GLuint shader)) \
    X(GLuint, glCreateProgram, (void)) \
    X(void,   glAttachShader, (GLuint program, GLuint shader)) \
    X(void,   glLinkProgram, (GLuint program)) \
    X(void,   glGetProgramiv, (GLuint program, GLenum pname, GLint* params)) \
    X(void,   glGetProgramInfoLog, (GLuint program, GLsizei maxLen, GLsizei* length, GLchar* infoLog)) \
    X(void,   glUseProgram, (GLuint program)) \
    X(void,   glDeleteProgram, (GLuint program)) \
    X(GLint,  glGetUniformLocation, (GLuint program, const GLchar* name)) \
    X(void,   glUniformMatrix4fv, (GLint location, GLsizei count, GLboolean transpose, const GLfloat* value)) \
    X(void,   glUniform1f, (GLint location, GLfloat v0)) \
    X(void,   glUniform3f, (GLint location, GLfloat v0, GLfloat v1, GLfloat v2)) \
    X(void,   glGenVertexArrays, (GLsizei n, GLuint* arrays)) \
    X(void,   glBindVertexArray, (GLuint array)) \
    X(void,   glDeleteVertexArrays, (GLsizei n, const GLuint* arrays)) \
    X(void,   glGenBuffers, (GLsizei n, GLuint* buffers)) \
    X(void,   glBindBuffer, (GLenum target, GLuint buffer)) \
    X(void,   glBufferData, (GLenum target, GLsizeiptr size, const void* data, GLenum usage)) \
    X(void,   glBufferSubData, (GLenum target, GLintptr offset, GLsizeiptr size, const void* data)) \
    X(void,   glDeleteBuffers, (GLsizei n, const GLuint* buffers)) \
    X(void,   glEnableVertexAttribArray, (GLuint index)) \
    X(void,   glVertexAttribPointer, (GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const void* pointer))

#define CAVE_GL_DECLARE(ret, name, args) extern ret (APIENTRY *name) args;
CAVE_GL_FUNCTIONS(CAVE_GL_DECLARE)
#undef CAVE_GL_DECLARE

// Returns null when the current driver has no such entry point.
[[nodiscard]] void* GetGlProc(const char* name);

// Must be called with a current OpenGL context. On failure the error
// carries the name of the first missing entry point.
[[nodiscard]] std::expected<void, std::string> LoadGlFunctions();
