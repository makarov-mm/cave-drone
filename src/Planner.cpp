#include "Planner.h"
#include "Config.h"
#include "VoxelDda.h"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr int kDirs[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
}

void Planner::Reset()
{
    m_complete = false;
    m_exhaustStreak = 0;
    m_time = 0.0;
    m_blacklist.clear();
}

void Planner::WorldToCell(const Vec3& p, int& x, int& y, int& z)
{
    x = static_cast<int>(std::floor(p.x / VOXEL_SIZE));
    y = static_cast<int>(std::floor(p.y / VOXEL_SIZE));
    z = static_cast<int>(std::floor(p.z / VOXEL_SIZE));
}

Vec3 Planner::CellCenter(int x, int y, int z)
{
    return Vec3(
        (static_cast<float>(x) + 0.5f) * VOXEL_SIZE,
        (static_cast<float>(y) + 0.5f) * VOXEL_SIZE,
        (static_cast<float>(z) + 0.5f) * VOXEL_SIZE);
}

bool Planner::IsGoal(const VoxelMap& map, int x, int y, int z)
{
    // A safe cell adjacent to an exploration frontier: close enough that
    // the lidar will reveal the unknown space behind it. The thick-unknown
    // requirement inside IsExplorationFrontier filters out phantom
    // frontiers created by sensor outliers.
    for (const int* d : kDirs)
        if (map.IsExplorationFrontier(x + d[0], y + d[1], z + d[2]))
            return true;
    return map.IsExplorationFrontier(x, y, z);
}

bool Planner::FindNearestSafe(const VoxelMap& map, int& x, int& y, int& z,
                              const Vec3* chordFrom) const
{
    auto acceptable = [&map, chordFrom](int cx, int cy, int cz)
    {
        if (!map.IsSafe(cx, cy, cz))
            return false;
        return chordFrom == nullptr ||
               ChordIsFree(map, *chordFrom, CellCenter(cx, cy, cz));
    };

    if (acceptable(x, y, z))
        return true;
    for (int r = 1; r <= 5; ++r)
        for (int dy = -r; dy <= r; ++dy)
            for (int dz = -r; dz <= r; ++dz)
                for (int dx = -r; dx <= r; ++dx)
                    if (acceptable(x + dx, y + dy, z + dz))
                    {
                        x += dx; y += dy; z += dz;
                        return true;
                    }
    return false;
}

template <std::predicate<int, int, int> GoalPredicate>
bool Planner::Bfs(const VoxelMap& map, const Vec3& startWorld, GoalPredicate&& isGoal,
                  std::vector<Vec3>& outPath, bool& exhausted, bool relaxed)
{
    outPath.clear();
    exhausted = false;

    auto traversable = [&map, relaxed](int x, int y, int z)
    {
        return relaxed ? map.IsFree(x, y, z) : map.IsSafe(x, y, z);
    };

    int sx, sy, sz;
    WorldToCell(startWorld, sx, sy, sz);
    if (!FindNearestSafe(map, sx, sy, sz, &startWorld))
    {
        if (!relaxed || !map.IsFree(sx, sy, sz))
            return false;
    }

    // Breadth-first over the grid: the queue is a plain vector read by
    // index, and each visited cell remembers its parent for reconstruction
    m_parent.clear();
    m_queue.clear();
    const uint64_t startKey = VoxelMap::PackKey(sx, sy, sz);
    m_parent.emplace(startKey, startKey);
    m_queue.push_back(startKey);

    uint64_t goalKey = 0;
    bool found = false;
    size_t head = 0;

    while (head < m_queue.size() && head < static_cast<size_t>(PLANNER_MAX_EXPANSIONS))
    {
        const uint64_t key = m_queue[head++];

        int x, y, z;
        VoxelMap::UnpackKey(key, x, y, z);

        if (isGoal(x, y, z))
        {
            goalKey = key;
            found = true;
            break;
        }

        for (const int* d : kDirs)
        {
            const int nx = x + d[0], ny = y + d[1], nz = z + d[2];
            if (!traversable(nx, ny, nz))
                continue;
            const uint64_t nkey = VoxelMap::PackKey(nx, ny, nz);
            if (m_parent.try_emplace(nkey, key).second)
                m_queue.push_back(nkey);
        }
    }

    if (!found)
    {
        exhausted = head == m_queue.size() && head < static_cast<size_t>(PLANNER_MAX_EXPANSIONS);
        return false;
    }

    // Reconstruct the grid path from the goal back to the start
    std::vector<Vec3> path;
    for (uint64_t key = goalKey;;)
    {
        int x, y, z;
        VoxelMap::UnpackKey(key, x, y, z);
        path.push_back(CellCenter(x, y, z));
        const uint64_t parent = m_parent[key];
        if (parent == key)
            break;
        key = parent;
    }
    std::ranges::reverse(path);
    // Keep the snapped cell center as the first waypoint: the chord from
    // the drone to it is validated by FindNearestSafe, and overwriting it
    // with the drone position can create a first leg that clips geometry
    if (Length(startWorld - path.front()) > 0.05f)
        path.insert(path.begin(), startWorld);
    else
        path.front() = startWorld;

    if (!relaxed)
        Smooth(map, path); // relaxed corridors fail the strict shortcut test
    outPath = std::move(path);
    return true;
}

bool Planner::Replan(const VoxelMap& map, const Vec3& startWorld, std::vector<Vec3>& outPath,
                     std::span<const Vec3> claimedGoals)
{
    const float claimSq = CLAIM_RADIUS * CLAIM_RADIUS;
    auto unclaimedGoal = [this, &map, claimedGoals, claimSq](int x, int y, int z)
    {
        if (!IsGoal(map, x, y, z))
            return false;
        const Vec3 c = CellCenter(x, y, z);
        if (IsBlacklisted(c))
            return false;
        for (const Vec3& g : claimedGoals)
        {
            const Vec3 d = c - g;
            if (Dot(d, d) < claimSq)
                return false;
        }
        return true;
    };

    bool exhausted = false;
    bool found = Bfs(map, startWorld, unclaimedGoal, outPath, exhausted);

    if (!found && !claimedGoals.empty())
    {
        // Every remaining frontier may simply be claimed by other agents;
        // retry with claims lifted (blacklist stays) so completion detection
        // stays correct and an otherwise idle drone still contributes.
        found = Bfs(map, startWorld,
                    [this, &map](int x, int y, int z)
                    {
                        return IsGoal(map, x, y, z) && !IsBlacklisted(CellCenter(x, y, z));
                    },
                    outPath, exhausted);
    }

    // Sensor noise makes cell classification flicker, which can briefly
    // pinch off a narrow passage and exhaust the search prematurely.
    // Declare completion only after several consecutive exhausted replans.
    if (!found && exhausted)
    {
        if (++m_exhaustStreak >= 12)
            m_complete = true;
    }
    else
    {
        m_exhaustStreak = 0;
    }
    return found;
}

bool Planner::PlanToPoint(const VoxelMap& map, const Vec3& startWorld,
                          const Vec3& goalWorld, std::vector<Vec3>& outPath,
                          bool& relaxedUsed)
{
    relaxedUsed = false;

    int gx, gy, gz;
    WorldToCell(goalWorld, gx, gy, gz);
    if (!FindNearestSafe(map, gx, gy, gz, &goalWorld))
        return false;

    auto atGoal = [gx, gy, gz](int x, int y, int z)
    { return x == gx && y == gy && z == gz; };

    // The chord from the snapped goal cell back to the true goal point is
    // validated by FindNearestSafe, so the final approach leg is flyable
    auto appendGoal = [&outPath, &goalWorld]()
    {
        if (Length(goalWorld - outPath.back()) > 0.05f)
            outPath.push_back(goalWorld);
    };

    bool exhausted = false;
    if (Bfs(map, startWorld, atGoal, outPath, exhausted))
    {
        appendGoal();
        return true;
    }
    if (!exhausted)
        return false; // expansion budget hit, retry later

    // Safe space does not connect to the goal: degraded tier through free
    // cells, guarded at flight time by the chord gate and reflex brake
    if (Bfs(map, startWorld, atGoal, outPath, exhausted, true))
    {
        appendGoal();
        relaxedUsed = true;
        return true;
    }
    return false;
}

void Planner::Advance(double dt)
{
    m_time += dt;
    std::erase_if(m_blacklist, [now = m_time](const BlacklistEntry& entry)
                  { return entry.expiresAt <= now; });
}

void Planner::BlacklistGoal(const Vec3& goalWorld)
{
    m_blacklist.push_back({goalWorld, m_time + BLACKLIST_TTL});
}

bool Planner::IsBlacklisted(const Vec3& p) const
{
    const float rSq = BLACKLIST_RADIUS * BLACKLIST_RADIUS;
    return std::ranges::any_of(m_blacklist, [&p, rSq](const BlacklistEntry& entry)
    {
        const Vec3 d = p - entry.position;
        return Dot(d, d) < rSq;
    });
}

bool Planner::ChordIsFree(const VoxelMap& map, const Vec3& a, const Vec3& b)
{
    const Vec3 delta = b - a;
    const float dist = Length(delta);
    if (dist < 1e-4f)
        return true;
    const Vec3 dir = delta * (1.0f / dist);

    // Exact DDA enumeration: point sampling can step over a corner cell
    // that a diagonal segment clips with a short chord, which is precisely
    // the geometry that causes wall grazing. The first cell (the drone's
    // own) is skipped so its transient classification cannot veto progress.
    VoxelDda dda(a, dir);
    dda.Step();
    for (; dda.EnterT() <= dist; dda.Step())
        if (!map.IsFree(dda.X(), dda.Y(), dda.Z()))
            return false;
    return true;
}

bool Planner::ProbeIsFree(const VoxelMap& map, const Vec3& from,
                          const Vec3& dir, float dist)
{
    VoxelDda dda(from, dir);
    dda.Step(); // own cell: transient classification must not self-veto
    for (; dda.EnterT() <= dist; dda.Step())
        if (map.Get(dda.X(), dda.Y(), dda.Z()) == CellState::Occupied)
            return false;
    return true;
}

bool Planner::LineOfSight(const VoxelMap& map, const Vec3& a, const Vec3& b) const
{
    const Vec3 delta = b - a;
    const float dist = Length(delta);
    if (dist < 1e-4f)
        return true;
    const Vec3 dir = delta * (1.0f / dist);
    constexpr float step = VOXEL_SIZE * 0.25f;
    for (float t = 0.0f; t <= dist; t += step)
    {
        const Vec3 p = a + dir * t;
        int x, y, z;
        WorldToCell(p, x, y, z);
        if (!map.IsSafe(x, y, z))
            return false;
    }
    return true;
}

void Planner::Smooth(const VoxelMap& map, std::vector<Vec3>& path) const
{
    if (path.size() < 3)
        return;
    std::vector<Vec3> result;
    result.push_back(path.front());
    size_t i = 0;
    while (i + 1 < path.size())
    {
        size_t best = i + 1;
        for (size_t j = path.size() - 1; j > i + 1; --j)
        {
            if (LineOfSight(map, path[i], path[j]))
            {
                best = j;
                break;
            }
        }
        result.push_back(path[best]);
        i = best;
    }
    path = std::move(result);
}

bool Planner::GoalStillWorthwhile(const VoxelMap& map, const Vec3& goalWorld) const
{
    int x, y, z;
    WorldToCell(goalWorld, x, y, z);
    return IsGoal(map, x, y, z) && !IsBlacklisted(goalWorld);
}

bool Planner::PathStillValid(const VoxelMap& map, std::span<const Vec3> path,
                             size_t fromIndex, bool relaxed) const
{
    if (path.empty())
        return false;
    const size_t end = std::min(path.size() - 1, fromIndex + 4);
    for (size_t i = fromIndex; i < end; ++i)
    {
        const bool ok = relaxed ? ChordIsFree(map, path[i], path[i + 1])
                                : LineOfSight(map, path[i], path[i + 1]);
        if (!ok)
            return false;
    }
    return true;
}
