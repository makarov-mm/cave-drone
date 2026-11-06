#include "GlLoader.h"

#define CAVE_GL_DEFINE(ret, name, args) ret (APIENTRY *name) args = nullptr;
CAVE_GL_FUNCTIONS(CAVE_GL_DEFINE)
#undef CAVE_GL_DEFINE

namespace
{
    void* GetProc(const char* name)
    {
        void* p = reinterpret_cast<void*>(wglGetProcAddress(name));
        // Drivers return small sentinels rather than null for unknown names
        if (p == nullptr || p == reinterpret_cast<void*>(1) ||
            p == reinterpret_cast<void*>(2) || p == reinterpret_cast<void*>(3) ||
            p == reinterpret_cast<void*>(-1))
        {
            HMODULE module = GetModuleHandleA("opengl32.dll");
            p = module ? reinterpret_cast<void*>(GetProcAddress(module, name)) : nullptr;
        }
        return p;
    }
}

std::expected<void, std::string> LoadGlFunctions()
{
#define CAVE_GL_LOAD(ret, name, args) \
    name = reinterpret_cast<decltype(name)>(GetProc(#name)); \
    if (name == nullptr) \
        return std::unexpected(std::string("missing OpenGL entry point: ") + #name);
    CAVE_GL_FUNCTIONS(CAVE_GL_LOAD)
#undef CAVE_GL_LOAD
    return {};
}
