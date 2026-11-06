#include "Window.h"
#include "GlLoader.h"
#include <algorithm>
#include <windowsx.h>

namespace
{
    constexpr int WGL_CONTEXT_MAJOR_VERSION_ARB = 0x2091;
    constexpr int WGL_CONTEXT_MINOR_VERSION_ARB = 0x2092;
    constexpr int WGL_CONTEXT_PROFILE_MASK_ARB = 0x9126;
    constexpr int WGL_CONTEXT_CORE_PROFILE_BIT_ARB = 0x00000001;

    using PFNWGLCREATECONTEXTATTRIBSARB = HGLRC (WINAPI*)(HDC, HGLRC, const int*);
    using PFNWGLSWAPINTERVALEXT = BOOL (WINAPI*)(int);

    template <typename Fn>
    Fn WglProc(const char* name)
    {
        return reinterpret_cast<Fn>(reinterpret_cast<void*>(wglGetProcAddress(name)));
    }
}

Window::~Window()
{
    if (m_hglrc != nullptr)
    {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(m_hglrc);
    }
    if (m_hdc != nullptr && m_hwnd != nullptr)
        ReleaseDC(m_hwnd, m_hdc);
}

LRESULT CALLBACK Window::WndProcStatic(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    Window* self = reinterpret_cast<Window*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));
    if (msg == WM_NCCREATE)
    {
        const CREATESTRUCTA* cs = reinterpret_cast<CREATESTRUCTA*>(lParam);
        SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
        self = reinterpret_cast<Window*>(cs->lpCreateParams);
    }
    if (self != nullptr)
        return self->WndProc(hwnd, msg, wParam, lParam);
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

LRESULT Window::WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    switch (msg)
    {
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    case WM_SIZE:
        m_minimized = wParam == static_cast<WPARAM>(SIZE_MINIMIZED);
        if (!m_minimized)
        {
            m_width = LOWORD(lParam);
            m_height = HIWORD(lParam);
        }
        return 0;
    case WM_KILLFOCUS:
        // Key-up and button-up events go to the new focus owner: forget
        // held keys so nothing stays stuck when the window comes back
        std::ranges::fill(m_input.keys, false);
        m_input.mouseDown = false;
        return 0;
    case WM_KEYDOWN:
        if (wParam < 256)
        {
            if (!m_input.keys[wParam])
                m_input.keysPressed[wParam] = true;
            m_input.keys[wParam] = true;
        }
        if (wParam == VK_ESCAPE)
            PostQuitMessage(0);
        return 0;
    case WM_KEYUP:
        if (wParam < 256)
            m_input.keys[wParam] = false;
        return 0;
    case WM_LBUTTONDOWN:
        m_input.mouseDown = true;
        m_input.mouseX = GET_X_LPARAM(lParam);
        m_input.mouseY = GET_Y_LPARAM(lParam);
        SetCapture(hwnd);
        return 0;
    case WM_LBUTTONUP:
    case WM_CAPTURECHANGED:
        m_input.mouseDown = false;
        if (msg == WM_LBUTTONUP)
            ReleaseCapture();
        return 0;
    case WM_MOUSEMOVE:
    {
        const int x = GET_X_LPARAM(lParam);
        const int y = GET_Y_LPARAM(lParam);
        if (m_input.mouseDown)
        {
            m_input.mouseDeltaX += x - m_input.mouseX;
            m_input.mouseDeltaY += y - m_input.mouseY;
        }
        m_input.mouseX = x;
        m_input.mouseY = y;
        return 0;
    }
    case WM_MOUSEWHEEL:
        m_input.wheelSteps += static_cast<float>(GET_WHEEL_DELTA_WPARAM(wParam)) / WHEEL_DELTA;
        return 0;
    default:
        return DefWindowProcA(hwnd, msg, wParam, lParam);
    }
}

std::expected<void, std::string> Window::Create(const char* title, int width, int height)
{
    // Physical pixels: no bitmap stretching on high-DPI displays
    SetProcessDPIAware();

    m_width = width;
    m_height = height;

    WNDCLASSA wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = WndProcStatic;
    wc.hInstance = GetModuleHandleA(nullptr);
    wc.hCursor = LoadCursorA(nullptr, reinterpret_cast<LPCSTR>(IDC_ARROW));
    wc.lpszClassName = "CaveDroneSimWindow";
    if (RegisterClassA(&wc) == 0)
        return std::unexpected("RegisterClass failed");

    RECT rect = {0, 0, width, height};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    m_hwnd = CreateWindowA(
        wc.lpszClassName, title, WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT,
        rect.right - rect.left, rect.bottom - rect.top,
        nullptr, nullptr, wc.hInstance, this);
    if (m_hwnd == nullptr)
        return std::unexpected("CreateWindow failed");

    m_hdc = GetDC(m_hwnd);
    if (auto context = CreateGlContext(); !context)
        return context;
    return LoadGlFunctions();
}

std::expected<void, std::string> Window::CreateGlContext()
{
    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    pfd.iLayerType = PFD_MAIN_PLANE;

    const int format = ChoosePixelFormat(m_hdc, &pfd);
    if (format == 0 || SetPixelFormat(m_hdc, format, &pfd) == FALSE)
        return std::unexpected("no OpenGL pixel format available for the window");

    // Legacy context first, to obtain wglCreateContextAttribsARB
    HGLRC legacy = wglCreateContext(m_hdc);
    if (legacy == nullptr || wglMakeCurrent(m_hdc, legacy) == FALSE)
        return std::unexpected("OpenGL context creation failed");

    auto createContextAttribs = WglProc<PFNWGLCREATECONTEXTATTRIBSARB>("wglCreateContextAttribsARB");
    HGLRC modern = nullptr;
    if (createContextAttribs != nullptr)
    {
        const int attribs[] = {
            WGL_CONTEXT_MAJOR_VERSION_ARB, 3,
            WGL_CONTEXT_MINOR_VERSION_ARB, 3,
            WGL_CONTEXT_PROFILE_MASK_ARB, WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
            0};
        modern = createContextAttribs(m_hdc, nullptr, attribs);
    }
    if (modern != nullptr && wglMakeCurrent(m_hdc, modern) != FALSE)
    {
        wglDeleteContext(legacy);
        m_hglrc = modern;
    }
    else
    {
        // Keep the legacy (compatibility) context; LoadGlFunctions reports
        // precisely which entry point is missing if it is too old
        if (modern != nullptr)
            wglDeleteContext(modern);
        wglMakeCurrent(m_hdc, legacy);
        m_hglrc = legacy;
    }

    if (auto swapInterval = WglProc<PFNWGLSWAPINTERVALEXT>("wglSwapIntervalEXT"))
        swapInterval(1);
    return {};
}

bool Window::PumpMessages()
{
    MSG msg;
    while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE))
    {
        if (msg.message == WM_QUIT)
            return false;
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }
    return true;
}

void Window::SwapBuffers() const
{
    ::SwapBuffers(m_hdc);
}

void Window::SetTitle(const char* title) const
{
    SetWindowTextA(m_hwnd, title);
}

void Window::EndFrameInput()
{
    m_input.mouseDeltaX = 0;
    m_input.mouseDeltaY = 0;
    m_input.wheelSteps = 0.0f;
    std::ranges::fill(m_input.keysPressed, false);
}
