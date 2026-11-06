#pragma once
#include "Config.h"
#include "Math.h"
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <unordered_set>

enum class CellState : uint8_t
{
    Unknown = 0,
    Free = 1,
    Occupied = 2
};

// Sparse chunked probabilistic occupancy grid. Each cell stores an integer
// log-odds value (OctoMap style): lidar returns add LOGODDS_HIT, rays
// passing through add LOGODDS_MISS. Classification into Unknown / Free /
// Occupied is derived from thresholds, so spurious returns from a noisy
// sensor appear briefly and then dissolve as contradicting evidence
// accumulates. Chunks are allocated lazily, so memory grows only with what
// the drone has actually observed; the scheme scales to unbounded worlds.
//
// Lookups remember the chunk they last touched: rays, probes and the
// planner's neighbourhood tests visit consecutive cells of the same chunk,
// so most accesses skip the hash table entirely.
class VoxelMap
{
public:
    struct Chunk
    {
        int cx, cy, cz;
        int8_t cells[CHUNK_SIZE * CHUNK_SIZE * CHUNK_SIZE] = {};
    };

    [[nodiscard]] static constexpr uint64_t PackKey(int x, int y, int z)
    {
        constexpr uint64_t bias = 1u << 20;
        return ((static_cast<uint64_t>(x) + bias) << 42) |
               ((static_cast<uint64_t>(y) + bias) << 21) |
                (static_cast<uint64_t>(z) + bias);
    }

    static constexpr void UnpackKey(uint64_t key, int& x, int& y, int& z)
    {
        constexpr int bias = 1 << 20;
        x = static_cast<int>((key >> 42) & 0x1FFFFF) - bias;
        y = static_cast<int>((key >> 21) & 0x1FFFFF) - bias;
        z = static_cast<int>(key & 0x1FFFFF) - bias;
    }

    [[nodiscard]] static constexpr CellState Classify(int8_t logOdds)
    {
        if (logOdds >= LOGODDS_OCC_THRESHOLD) return CellState::Occupied;
        if (logOdds <= LOGODDS_FREE_THRESHOLD) return CellState::Free;
        return CellState::Unknown;
    }

    [[nodiscard]] CellState Get(int x, int y, int z) const
    {
        const Chunk* chunk = FindChunk(FloorDiv(x), FloorDiv(y), FloorDiv(z));
        return chunk == nullptr ? CellState::Unknown : Classify(chunk->cells[LocalIndexOf(x, y, z)]);
    }

    // Bayesian-style evidence updates from the sensor
    void IntegrateHit(int x, int y, int z)  { Integrate(x, y, z, LOGODDS_HIT); }
    void IntegrateMiss(int x, int y, int z) { Integrate(x, y, z, LOGODDS_MISS); }

    [[nodiscard]] bool IsFree(int x, int y, int z) const { return Get(x, y, z) == CellState::Free; }

    // Free cell whose entire 26-neighborhood is known free: safe to fly
    // through. This keeps the planned path centerline at least one full
    // voxel away from any wall in every direction, which absorbs the
    // controller's overshoot in turns.
    [[nodiscard]] bool IsSafe(int x, int y, int z) const;

    // Free cell bordering unexplored space
    [[nodiscard]] bool IsFrontier(int x, int y, int z) const
    {
        return IsFree(x, y, z) && CountUnknownNeighbors(x, y, z) > 0;
    }

    // Unknown cell that is part of a locally thick unknown region (at least
    // 3 unknown face neighbors). Sensor outliers create isolated unknown
    // cells inside well-observed space; those produce phantom frontiers that
    // would make the drone chase noise. Genuinely unexplored space is thick.
    [[nodiscard]] bool IsThickUnknown(int x, int y, int z) const
    {
        return Get(x, y, z) == CellState::Unknown && CountUnknownNeighbors(x, y, z) >= 3;
    }

    // Frontier worth flying to: free cell bordering a thick unknown region
    [[nodiscard]] bool IsExplorationFrontier(int x, int y, int z) const
    {
        if (!IsFree(x, y, z)) return false;
        return IsThickUnknown(x + 1, y, z) || IsThickUnknown(x - 1, y, z) ||
               IsThickUnknown(x, y + 1, z) || IsThickUnknown(x, y - 1, z) ||
               IsThickUnknown(x, y, z + 1) || IsThickUnknown(x, y, z - 1);
    }

    [[nodiscard]] const std::unordered_map<uint64_t, std::unique_ptr<Chunk>>& Chunks() const { return m_chunks; }
    [[nodiscard]] std::unordered_set<uint64_t>& DirtyChunks() { return m_dirty; }

    // Distance along a unit direction to the first observed-occupied cell,
    // capped at maxDist. Used by the chase camera so discovered walls do not
    // block the view of the drone. Undiscovered geometry is not rendered,
    // so it intentionally does not occlude.
    [[nodiscard]] float OccludedDistance(const Vec3& origin, const Vec3& dir, float maxDist) const;

    [[nodiscard]] int FreeCount() const { return m_freeCount; }
    [[nodiscard]] int OccupiedCount() const { return m_occupiedCount; }

    void Clear();

private:
    std::unordered_map<uint64_t, std::unique_ptr<Chunk>> m_chunks;
    std::unordered_set<uint64_t> m_dirty;
    int m_freeCount = 0;
    int m_occupiedCount = 0;
    // Last chunk looked up (chunks never move once allocated)
    mutable uint64_t m_cachedKey = ~0ull;
    mutable Chunk* m_cachedChunk = nullptr;

    [[nodiscard]] static constexpr int FloorDiv(int v)
    {
        return v >= 0 ? v / CHUNK_SIZE : (v - CHUNK_SIZE + 1) / CHUNK_SIZE;
    }

    [[nodiscard]] static constexpr int LocalIndex(int lx, int ly, int lz)
    {
        return (ly * CHUNK_SIZE + lz) * CHUNK_SIZE + lx;
    }

    // Local index of a global cell inside its chunk
    [[nodiscard]] static constexpr int LocalIndexOf(int x, int y, int z)
    {
        return LocalIndex(x - FloorDiv(x) * CHUNK_SIZE, y - FloorDiv(y) * CHUNK_SIZE, z - FloorDiv(z) * CHUNK_SIZE);
    }

    [[nodiscard]] Chunk* FindChunk(int cx, int cy, int cz) const;
    Chunk& GetOrCreateChunk(int cx, int cy, int cz);
    [[nodiscard]] int CountUnknownNeighbors(int x, int y, int z) const;
    void Integrate(int x, int y, int z, int delta);
    void MarkDirtyAround(int x, int y, int z);
};
