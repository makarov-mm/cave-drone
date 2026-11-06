#include "Fleet.h"
#include "Config.h"
#include <cmath>
#include <numbers>

void Fleet::Reset(const World& world, uint32_t seed, int count)
{
    m_agents.clear();
    m_agents.resize(static_cast<size_t>(count));
    const Vec3 center = world.StartPosition();
    for (int i = 0; i < count; ++i)
    {
        Agent& agent = m_agents[static_cast<size_t>(i)];
        const float angle = 2.0f * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(count);
        agent.home = center + Vec3{std::cos(angle) * 1.5f, 0.0f, std::sin(angle) * 1.5f};
        agent.drone.Reset(agent.home);
        agent.lidar = Lidar(seed * 31u + static_cast<uint32_t>(i) * 977u + 12345u);
        agent.planner.Reset();
    }
    m_phase = Phase::Exploring;
    m_trailTimer = 0.0;
}

void Fleet::Update(double dt, const World& world, VoxelMap& map, std::vector<Vec3>* hitSink)
{
    // Sense: every agent integrates noisy evidence into the shared map
    for (Agent& agent : m_agents)
    {
        agent.lidar.Scan(agent.drone.Position(), world, map, hitSink);
        agent.planner.Advance(dt);
    }

    // Plan
    switch (m_phase)
    {
    case Phase::Exploring:
    {
        bool allComplete = true;
        for (Agent& agent : m_agents)
        {
            UpdateExploring(agent, map, dt);
            allComplete = allComplete && agent.planner.ExplorationComplete();
        }
        if (allComplete)
        {
            m_phase = Phase::Returning;
            for (Agent& agent : m_agents)
            {
                agent.path.clear();
                agent.replanTimer = 0.0;
                agent.stallTimer = 0.0;
                agent.bestDistToEnd = 1e9f;
            }
        }
        break;
    }
    case Phase::Returning:
    {
        bool allHome = true;
        for (Agent& agent : m_agents)
        {
            UpdateReturning(agent, map, dt);
            allHome = allHome && agent.atHome;
        }
        if (allHome)
            m_phase = Phase::Home;
        break;
    }
    case Phase::Home:
        break;
    }

    // Act
    for (Agent& agent : m_agents)
        Fly(agent, map, dt);
    RecordTrails(dt);
}

void Fleet::UpdateExploring(Agent& agent, const VoxelMap& map, double dt)
{
    agent.replanTimer -= dt;
    const bool pathBlocked = !agent.path.empty() &&
        !agent.planner.PathStillValid(map, agent.path, agent.drone.PathProgress());
    const bool goalDone = !agent.path.empty() &&
        !agent.planner.GoalStillWorthwhile(map, agent.path.back());
    const bool wantReplan = agent.path.empty() || pathBlocked ||
                            (agent.replanTimer <= 0.0 && goalDone);
    if (wantReplan && !agent.planner.ExplorationComplete())
    {
        if (agent.planner.Replan(map, agent.drone.Position(), agent.path, ClaimsAgainst(agent)))
            agent.drone.ResetPathProgress();
        else
            agent.path.clear();
        agent.replanTimer = REPLAN_INTERVAL;
    }

    // Livelock guard: the drone sits at a goal but the frontier behind it
    // never resolves (lidar can only see it at grazing angles). Give up on
    // those cells so exploration moves elsewhere.
    const bool atGoal = !agent.path.empty() &&
        Length(agent.path.back() - agent.drone.Position()) < 1.0f &&
        agent.drone.Speed() < 0.4f;
    agent.stuckTimer = atGoal ? agent.stuckTimer + dt : 0.0;
    if (agent.stuckTimer > 1.5 || (agent.drone.ReflexSaturated() && !agent.path.empty()))
    {
        agent.planner.BlacklistGoal(agent.path.empty() ? agent.drone.Position()
                                                       : agent.path.back());
        agent.path.clear();
        agent.replanTimer = 0.0;
        agent.stuckTimer = 0.0;
    }
}

void Fleet::UpdateReturning(Agent& agent, const VoxelMap& map, double dt)
{
    if (agent.atHome)
        return;

    if (Length(agent.home - agent.drone.Position()) < 1.0f && agent.drone.Speed() < 0.5f)
    {
        agent.atHome = true;
        agent.path.clear();
        return;
    }

    // Route commitment: noisy classification makes a pinch point flicker
    // between passable and blocked, and replanning on every flicker made
    // the drone thrash between the direct route and a detour for minutes.
    // The chord gate and reflex layer already prevent flying into anything
    // the map marks non-free, so a stale path is safe to keep following.
    // Replan only when there is no path, or when progress toward the path
    // end has genuinely stalled.
    if (!agent.path.empty())
    {
        const float distToEnd = Length(agent.path.back() - agent.drone.Position());
        if (distToEnd < agent.bestDistToEnd - 0.3f)
        {
            agent.bestDistToEnd = distToEnd;
            agent.stallTimer = 0.0;
        }
        else
        {
            agent.stallTimer += dt;
        }
    }

    agent.replanTimer -= dt;
    const bool stalled = !agent.path.empty() && agent.stallTimer > 4.0;
    if (agent.path.empty() ? agent.replanTimer <= 0.0 : stalled)
    {
        if (agent.planner.PlanToPoint(map, agent.drone.Position(), agent.home,
                                      agent.path, agent.relaxedPath))
            agent.drone.ResetPathProgress();
        else
            agent.path.clear(); // hold position, retry next interval
        agent.replanTimer = REPLAN_INTERVAL * 2.0;
        agent.stallTimer = 0.0;
        agent.bestDistToEnd = 1e9f;
    }
}

void Fleet::Fly(Agent& agent, const VoxelMap& map, double dt) const
{
    // Fixed-substep physics with mutual separation and a pursuit chord
    // bounded by the observed map
    const Vec3 separation = SeparationFor(agent);
    const Drone::ChordClear chordClear =
        [&map](const Vec3& a, const Vec3& b) { return Planner::ChordIsFree(map, a, b); };
    const Drone::ProbeClear probeClear =
        [&map](const Vec3& from, const Vec3& dir, float dist) { return Planner::ProbeIsFree(map, from, dir, dist); };
    constexpr float subStep = 1.0f / 240.0f;
    for (float remaining = static_cast<float>(dt); remaining > 0.0f; remaining -= subStep)
        agent.drone.Update(std::fmin(remaining, subStep), agent.path, separation, chordClear, probeClear);
}

Vec3 Fleet::SeparationFor(const Agent& agent) const
{
    // Velocity-space repulsion: agents inside SEPARATION_DIST push each
    // other apart, so crossing paths do not lead to visual mid-air merges.
    Vec3 push;
    for (const Agent& other : m_agents)
    {
        if (&other == &agent)
            continue;
        const Vec3 delta = agent.drone.Position() - other.drone.Position();
        const float d = Length(delta);
        if (d < 1e-4f || d > SEPARATION_DIST)
            continue;
        push += delta * (SEPARATION_GAIN * (SEPARATION_DIST - d) / (SEPARATION_DIST * d));
    }
    const float len = Length(push);
    if (len > SEPARATION_MAX)
        push *= SEPARATION_MAX / len;
    return push;
}

std::span<const Vec3> Fleet::ClaimsAgainst(const Agent& agent)
{
    m_claims.clear();
    for (const Agent& other : m_agents)
        if (&other != &agent && !other.path.empty())
            m_claims.push_back(other.path.back());
    return m_claims;
}

void Fleet::RecordTrails(double dt)
{
    m_trailTimer -= dt;
    if (m_trailTimer > 0.0)
        return;
    m_trailTimer = 0.1;
    for (Agent& agent : m_agents)
    {
        agent.trail.push_back(agent.drone.Position());
        if (agent.trail.size() > 3000)
            agent.trail.erase(agent.trail.begin(), agent.trail.begin() + 500);
    }
}
