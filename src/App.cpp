#include "App.h"
#include "Config.h"
#include "Hud.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <iterator>
#include <numbers>
#include <thread>

namespace
{
    // Per-agent colors: flight trail and planned path
    constexpr Vec3 kTrailColors[] = {
        {0.85f, 0.45f, 0.10f}, {0.85f, 0.20f, 0.55f}, {0.90f, 0.85f, 0.20f},
        {0.30f, 0.60f, 0.95f}, {0.60f, 0.90f, 0.60f}};
    constexpr Vec3 kPathColors[] = {
        {0.15f, 0.85f, 0.95f}, {0.95f, 0.55f, 0.95f}, {0.95f, 0.95f, 0.60f},
        {0.55f, 0.75f, 1.00f}, {0.70f, 1.00f, 0.70f}};
    constexpr size_t kColorCount = std::size(kTrailColors);
    constexpr float kTwoPi = 2.0f * std::numbers::pi_v<float>;
}

std::expected<void, std::string> App::Init()
{
    if (auto created = m_window.Create("CaveDroneSim", 1440, 900); !created)
        return created;

    glEnable(GL_DEPTH_TEST);
    glClearColor(0.01f, 0.02f, 0.01f, 1.0f);

    const std::pair<const char*, std::expected<void, std::string>> results[] = {
        {"voxel renderer", m_voxelRenderer.Init()},
        {"truth renderer", m_truthRenderer.Init()},
        {"point cloud renderer", m_pointCloud.Init()},
        {"dust renderer", m_dust.Init()},
        {"line renderer", m_lineRenderer.Init()},
        {"drone renderer", m_droneRenderer.Init()}};
    for (const auto& [name, result] : results)
        if (!result)
            return std::unexpected(std::format("{}: {}", name, result.error()));

    ResetSimulation(m_seed);
    return {};
}

void App::ResetSimulation(uint32_t seed)
{
    m_seed = seed;
    m_world.Generate(seed);
    m_truthRenderer.Build(m_world);
    m_map.Clear();
    m_voxelRenderer.Shutdown();
    m_pointCloud.Clear();
    m_fleet.Reset(m_world, seed, DRONE_COUNT);

    m_camera.Snap(m_world.StartPosition());
    m_focus = 0;
    m_overviewInit = false; // re-frame the inset on the new map
}

void App::HandleInput()
{
    InputState& input = m_window.Input();

    if (input.mouseDown)
        m_camera.Rotate(static_cast<float>(input.mouseDeltaX) * -0.008f,
                        static_cast<float>(input.mouseDeltaY) * 0.008f);
    if (input.wheelSteps != 0.0f)
        m_camera.Zoom(input.wheelSteps);

    if (input.keysPressed[VK_SPACE])
        m_paused = !m_paused;
    if (input.keysPressed['R'])
        ResetSimulation(m_seed * 1664525u + 1013904223u);
    if (input.keysPressed['C'])
        m_camera.ToggleMode();
    if (input.keysPressed['V'])
        m_splitView = !m_splitView;
    if (input.keysPressed['M'])
        m_showOverview = !m_showOverview;
    if (input.keysPressed['H'])
        m_showHud = !m_showHud;
    if (input.keysPressed['G'])
    {
        switch (m_mapStyle)
        {
        case MapStyle::Voxels:     m_mapStyle = MapStyle::PointCloud; break;
        case MapStyle::PointCloud: m_mapStyle = MapStyle::Both; break;
        case MapStyle::Both:
            m_mapStyle = MapStyle::Voxels;
            m_pointCloud.Clear(); // restart accumulation next time
            break;
        }
    }
    for (size_t i = 0; i < m_fleet.Size() && i < 9; ++i)
        if (input.keysPressed['1' + i])
            m_focus = i;
}

void App::Render()
{
    const int w = m_window.Width() > 0 ? m_window.Width() : 1;
    const int h = m_window.Height() > 0 ? m_window.Height() : 1;
    glViewport(0, 0, w, h);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (m_splitView)
    {
        // Exyn-style layout: onboard camera view on top, reconstructed map
        // below, with a thin divider between the panes.
        const int paneH = (h - 2) / 2;
        RenderFpvPane(0, h - paneH, w, paneH);
        glClear(GL_DEPTH_BUFFER_BIT);
        RenderMapPane(0, 0, w, paneH);
    }
    else
    {
        RenderMapPane(0, 0, w, h);
    }

    if (m_showOverview)
    {
        // Rotating whole-map overview inset in the bottom-right corner
        const int size = static_cast<int>(static_cast<float>(w < h ? w : h) * 0.30f);
        if (size > 80)
            RenderOverviewPane(w - size - 12, 12, size, size);
    }
}

void App::RenderOverviewPane(int x, int y, int w, int h)
{
    Vec3 mn, mx;
    if (!m_voxelRenderer.ComputeBounds(mn, mx))
        return;

    // Fit the whole explored region; smooth center and distance so the
    // inset does not jump when new chunks appear at the edges
    constexpr float fov = 0.9f;
    const Vec3 center = (mn + mx) * 0.5f;
    const float dist = (0.5f * Length(mx - mn) + 4.0f) / std::tan(fov * 0.5f);
    if (!m_overviewInit)
    {
        m_overviewCenter = center;
        m_overviewDist = dist;
        m_overviewInit = true;
    }
    const float blend = 1.0f - std::exp(-2.0f * m_frameDt);
    m_overviewCenter = Lerp(m_overviewCenter, center, blend);
    m_overviewDist += (dist - m_overviewDist) * blend;

    constexpr float pitch = 0.62f;
    const Vec3 dir{
        std::cos(pitch) * std::sin(m_overviewYaw),
        std::sin(pitch),
        std::cos(pitch) * std::cos(m_overviewYaw)};
    const Vec3 eye = m_overviewCenter + dir * m_overviewDist;

    // Framed inset: clear a slightly larger rect as the border, then the
    // pane itself (color and depth) inside it
    glEnable(GL_SCISSOR_TEST);
    glScissor(x - 2, y - 2, w + 4, h + 4);
    glClearColor(0.20f, 0.45f, 0.25f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glScissor(x, y, w, h);
    glClearColor(0.004f, 0.010f, 0.006f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(0.01f, 0.02f, 0.01f, 1.0f);

    glViewport(x, y, w, h);
    const Mat4 proj = Mat4::Perspective(fov, static_cast<float>(w) / static_cast<float>(h), 0.5f, 500.0f);
    const Mat4 viewProj = proj * Mat4::LookAt(eye, m_overviewCenter, Vec3{0.0f, 1.0f, 0.0f});

    // Nearly no fog and subtler effects: the overview camera is far away
    m_voxelRenderer.Draw(viewProj, eye, 0.003f, m_time, FocusedDrone().Position(), 0.5f);
    if (ShowPointCloud())
        m_pointCloud.Draw(viewProj, eye);

    // Drone beacons: vertical lines in agent colors, readable at any zoom
    m_lineRenderer.Begin();
    for (size_t i = 0; i < m_fleet.Size(); ++i)
    {
        const Vec3 p = m_fleet.At(i).drone.Position();
        m_lineRenderer.AddLine(p, p + Vec3{0.0f, 4.0f, 0.0f}, kTrailColors[i % kColorCount]);
    }
    m_lineRenderer.Draw(viewProj);

    for (const Agent& agent : m_fleet.Agents())
        m_droneRenderer.Draw(viewProj, agent.drone);
}

void App::RenderMapPane(int x, int y, int w, int h)
{
    glViewport(x, y, w, h);
    const Mat4 proj = Mat4::Perspective(1.05f, static_cast<float>(w) / static_cast<float>(h), 0.1f, 300.0f);
    const Mat4 viewProj = proj * m_camera.View();

    if (ShowVoxels())
        m_voxelRenderer.Draw(viewProj, m_camera.Eye(), 0.030f, m_time, FocusedDrone().Position(), 1.0f);
    if (ShowPointCloud())
        m_pointCloud.Draw(viewProj, m_camera.Eye());

    m_lineRenderer.Begin();
    for (size_t i = 0; i < m_fleet.Size(); ++i)
    {
        const Agent& agent = m_fleet.At(i);
        const Vec3& trailColor = kTrailColors[i % kColorCount];
        const Vec3& pathColor = kPathColors[i % kColorCount];

        m_lineRenderer.AddPolyline(agent.trail, trailColor);
        if (!agent.path.empty())
        {
            m_lineRenderer.AddPolyline(agent.path, pathColor);
            const Vec3& g = agent.path.back();
            constexpr float s = 0.4f;
            m_lineRenderer.AddLine(g - Vec3{s, 0, 0}, g + Vec3{s, 0, 0}, pathColor);
            m_lineRenderer.AddLine(g - Vec3{0, s, 0}, g + Vec3{0, s, 0}, pathColor);
            m_lineRenderer.AddLine(g - Vec3{0, 0, s}, g + Vec3{0, 0, s}, pathColor);
        }
    }
    m_lineRenderer.Draw(viewProj);

    for (const Agent& agent : m_fleet.Agents())
        m_droneRenderer.Draw(viewProj, agent.drone);
}

void App::RenderFpvPane(int x, int y, int w, int h)
{
    glViewport(x, y, w, h);

    // Onboard camera of the focused drone: mounted slightly above and ahead
    // of the body center, using the physical orientation, so the picture
    // banks into turns exactly like real FPV footage.
    const Drone& focused = FocusedDrone();
    const Quat& q = focused.Orientation();
    const Vec3 forward = q.Rotate(Vec3{0.0f, 0.0f, 1.0f});
    const Vec3 up = q.Rotate(Vec3{0.0f, 1.0f, 0.0f});
    const Vec3 eye = focused.Position() + forward * 0.18f + up * 0.06f;

    const Mat4 proj = Mat4::Perspective(1.35f, static_cast<float>(w) / static_cast<float>(h), 0.05f, 120.0f);
    const Mat4 viewProj = proj * Mat4::LookAt(eye, eye + forward, up);
    m_truthRenderer.Draw(viewProj, focused.Position());

    // Other fleet members are physically present in the cave, so the
    // onboard camera sees them when they cross its view
    for (size_t i = 0; i < m_fleet.Size(); ++i)
        if (i != m_focus)
            m_droneRenderer.Draw(viewProj, m_fleet.At(i).drone);

    // Dust motes drifting through the headlight beam
    m_dust.Draw(viewProj, focused.Position());

    // Screen-space HUD over the camera picture
    if (m_showHud)
    {
        glDisable(GL_DEPTH_TEST);
        m_lineRenderer.Begin();
        Hud::Draw(m_lineRenderer, w, h, focused, static_cast<int>(m_focus), StatusText(true));
        const Mat4 ortho = Mat4::Ortho(0.0f, static_cast<float>(w), 0.0f, static_cast<float>(h), -1.0f, 1.0f);
        m_lineRenderer.Draw(ortho);
        glEnable(GL_DEPTH_TEST);
    }
}

const char* App::StatusText(bool upperCase) const
{
    if (m_paused)
        return upperCase ? "PAUSED" : "paused";
    switch (m_fleet.CurrentPhase())
    {
    case Fleet::Phase::Returning: return upperCase ? "RETURN TO HOME" : "returning home";
    case Fleet::Phase::Home:      return upperCase ? "MISSION COMPLETE" : "mission complete";
    case Fleet::Phase::Exploring: break;
    }
    return upperCase ? "EXPLORING" : "exploring";
}

void App::UpdateTitle(double fps)
{
    const char* camMode = m_camera.GetMode() == Camera::Mode::Chase ? "chase" : "orbit";
    const std::string title = std::format(
        "CaveDroneSim | {} | {} drones, fpv {} | cam {} | free {} occ {} | chunks {}/{} | "
        "{:.0f} fps | 1-{} focus, G map style, H hud, M overview, V split, C camera, Space, R",
        StatusText(false), m_fleet.Size(), m_focus + 1, camMode,
        m_map.FreeCount(), m_map.OccupiedCount(),
        m_voxelRenderer.DrawnChunkCount(), m_voxelRenderer.MeshedChunkCount(),
        fps, m_fleet.Size());
    m_window.SetTitle(title.c_str());
}

int App::Run()
{
    using Clock = std::chrono::steady_clock;
    Clock::time_point prev = Clock::now();

    while (m_window.PumpMessages())
    {
        const Clock::time_point now = Clock::now();
        const double dt = std::min(std::chrono::duration<double>(now - prev).count(), 0.1);
        prev = now;

        if (m_window.Minimized())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            m_window.EndFrameInput();
            continue;
        }

        HandleInput();
        m_frameDt = static_cast<float>(dt);
        m_time += dt;
        m_overviewYaw += static_cast<float>(dt) * 0.15f; // slow spin, runs even when paused
        if (m_overviewYaw > kTwoPi)
            m_overviewYaw -= kTwoPi;
        if (!m_paused)
        {
            // Measured hit points feed the point cloud only while it is shown
            m_hitBuffer.clear();
            m_fleet.Update(dt, m_world, m_map, ShowPointCloud() ? &m_hitBuffer : nullptr);
            m_pointCloud.AddPoints(m_hitBuffer);
        }

        m_voxelRenderer.UpdateMeshes(m_map, MESH_REBUILDS_PER_FRAME, m_time);
        const Drone& focused = FocusedDrone();
        m_camera.Update(static_cast<float>(dt), focused.Position(), focused.Velocity(), m_map);
        m_dust.Update(static_cast<float>(dt), focused.Position());

        Render();
        m_window.SwapBuffers();
        m_window.EndFrameInput();

        ++m_framesSinceTitle;
        m_secondsSinceTitle += dt;
        m_titleTimer -= dt;
        if (m_titleTimer <= 0.0)
        {
            UpdateTitle(m_secondsSinceTitle > 1e-6 ? m_framesSinceTitle / m_secondsSinceTitle : 0.0);
            m_framesSinceTitle = 0;
            m_secondsSinceTitle = 0.0;
            m_titleTimer = 0.25;
        }
    }
    return 0;
}
