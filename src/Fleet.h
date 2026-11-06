#pragma once
#include "Drone.h"
#include "Lidar.h"
#include "Math.h"
#include "Planner.h"
#include "VoxelMap.h"
#include "World.h"
#include <cstdint>
#include <span>
#include <vector>

// One autonomous agent of the fleet. All agents integrate their lidar
// evidence into the same shared map (an ideal-communication model of map
// sharing) and coordinate through goal claims in the planner.
struct Agent
{
    Drone drone;
    Lidar lidar{0};
    Planner planner;
    std::vector<Vec3> path;
    std::vector<Vec3> trail;
    double replanTimer = 0.0;
    double stuckTimer = 0.0;
    Vec3 home;
    bool atHome = false;
    bool relaxedPath = false;
    double stallTimer = 0.0;
    float bestDistToEnd = 1e9f;
};

// The multi-agent sense-plan-act loop, independent of any rendering:
// every frame each agent scans, replans when its path is gone or blocked,
// and flies with fixed-substep physics guarded by the observed map.
// Exploration ends when every planner has exhausted its frontiers; the
// fleet then returns to its pads through the map it built.
class Fleet
{
public:
    enum class Phase { Exploring, Returning, Home };

    // Spawns `count` agents in a ring inside the start chamber
    void Reset(const World& world, uint32_t seed, int count);

    // One simulation step. Measured lidar hit points of this step are
    // appended to hitSink when given (point-cloud visualization).
    void Update(double dt, const World& world, VoxelMap& map, std::vector<Vec3>* hitSink);

    [[nodiscard]] std::span<const Agent> Agents() const { return m_agents; }
    [[nodiscard]] const Agent& At(size_t index) const { return m_agents[index]; }
    [[nodiscard]] size_t Size() const { return m_agents.size(); }
    [[nodiscard]] Phase CurrentPhase() const { return m_phase; }

private:
    std::vector<Agent> m_agents;
    std::vector<Vec3> m_claims; // scratch for ClaimsAgainst
    Phase m_phase = Phase::Exploring;
    double m_trailTimer = 0.0;

    void UpdateExploring(Agent& agent, const VoxelMap& map, double dt);
    void UpdateReturning(Agent& agent, const VoxelMap& map, double dt);
    void Fly(Agent& agent, const VoxelMap& map, double dt) const;
    [[nodiscard]] Vec3 SeparationFor(const Agent& agent) const;
    [[nodiscard]] std::span<const Vec3> ClaimsAgainst(const Agent& agent);
    void RecordTrails(double dt);
};
