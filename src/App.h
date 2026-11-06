#pragma once
#include "Window.h"
#include "Camera.h"
#include "World.h"
#include "VoxelMap.h"
#include "Fleet.h"
#include "VoxelRenderer.h"
#include "TruthRenderer.h"
#include "PointCloudRenderer.h"
#include "DustRenderer.h"
#include "LineRenderer.h"
#include "DroneRenderer.h"
#include <cstdint>
#include <expected>
#include <string>
#include <vector>

// Window, input, cameras and the three panes (FPV, map, overview inset)
// around the platform-independent simulation in Fleet.
class App
{
public:
    [[nodiscard]] std::expected<void, std::string> Init();
    int Run();

private:
    enum class MapStyle { Voxels, PointCloud, Both };

    Window m_window;
    Camera m_camera;
    World m_world;
    VoxelMap m_map;
    Fleet m_fleet;
    VoxelRenderer m_voxelRenderer;
    TruthRenderer m_truthRenderer;
    PointCloudRenderer m_pointCloud;
    DustRenderer m_dust;
    LineRenderer m_lineRenderer;
    DroneRenderer m_droneRenderer;
    std::vector<Vec3> m_hitBuffer;

    // Rotating overview inset
    bool m_showOverview = true;
    float m_overviewYaw = 0.0f;
    Vec3 m_overviewCenter;
    float m_overviewDist = 30.0f;
    bool m_overviewInit = false;

    float m_frameDt = 0.016f;
    double m_time = 0.0;
    uint32_t m_seed = 1u;
    size_t m_focus = 0;
    bool m_paused = false;
    bool m_splitView = true;
    bool m_showHud = true;
    MapStyle m_mapStyle = MapStyle::Voxels;

    // Title refresh: frames are averaged over the interval
    double m_titleTimer = 0.0;
    int m_framesSinceTitle = 0;
    double m_secondsSinceTitle = 0.0;

    [[nodiscard]] const Drone& FocusedDrone() const { return m_fleet.At(m_focus).drone; }
    [[nodiscard]] bool ShowVoxels() const { return m_mapStyle != MapStyle::PointCloud; }
    [[nodiscard]] bool ShowPointCloud() const { return m_mapStyle != MapStyle::Voxels; }

    void ResetSimulation(uint32_t seed);
    void HandleInput();
    void Render();
    void RenderMapPane(int x, int y, int w, int h);
    void RenderFpvPane(int x, int y, int w, int h);
    void RenderOverviewPane(int x, int y, int w, int h);
    void UpdateTitle(double fps);
    [[nodiscard]] const char* StatusText(bool upperCase) const;
};
