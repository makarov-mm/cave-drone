#pragma once
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <expected>
#include <string>

struct InputState
{
    bool keys[256] = {};
    bool keysPressed[256] = {};   // edge-triggered, cleared each frame
    bool mouseDown = false;
    int  mouseX = 0, mouseY = 0;
    int  mouseDeltaX = 0, mouseDeltaY = 0;
    float wheelSteps = 0.0f;      // wheel notches this frame (fractional for free-spinning wheels)
};

// Win32 window with an OpenGL 3.3 core context and per-frame input state.
class Window
{
public:
    Window() = default;
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] std::expected<void, std::string> Create(const char* title, int width, int height);
    bool PumpMessages();           // returns false when the app should quit
    void SwapBuffers() const;
    void SetTitle(const char* title) const;
    void EndFrameInput();          // clears per-frame input deltas

    [[nodiscard]] int Width() const { return m_width; }
    [[nodiscard]] int Height() const { return m_height; }
    [[nodiscard]] bool Minimized() const { return m_minimized; }
    [[nodiscard]] InputState& Input() { return m_input; }

private:
    HWND m_hwnd = nullptr;
    HDC m_hdc = nullptr;
    HGLRC m_hglrc = nullptr;
    int m_width = 0;
    int m_height = 0;
    bool m_minimized = false;
    InputState m_input;

    static LRESULT CALLBACK WndProcStatic(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);
    LRESULT WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);
    [[nodiscard]] std::expected<void, std::string> CreateGlContext();
};
