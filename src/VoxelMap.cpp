#include "VoxelMap.h"
#include "VoxelDda.h"

VoxelMap::Chunk* VoxelMap::FindChunk(int cx, int cy, int cz) const
{
    const uint64_t key = PackKey(cx, cy, cz);
    if (key == m_cachedKey)
        return m_cachedChunk;
    auto it = m_chunks.find(key);
    m_cachedKey = key; // misses are cached too: unknown space is probed repeatedly
    m_cachedChunk = it == m_chunks.end() ? nullptr : it->second.get();
    return m_cachedChunk;
}

VoxelMap::Chunk& VoxelMap::GetOrCreateChunk(int cx, int cy, int cz)
{
    if (Chunk* existing = FindChunk(cx, cy, cz))
        return *existing;
    auto chunk = std::make_unique<Chunk>();
    chunk->cx = cx;
    chunk->cy = cy;
    chunk->cz = cz;
    Chunk& created = *chunk;
    const uint64_t key = PackKey(cx, cy, cz);
    m_chunks.emplace(key, std::move(chunk));
    m_cachedKey = key;
    m_cachedChunk = &created;
    return created;
}

bool VoxelMap::IsSafe(int x, int y, int z) const
{
    const int cx = FloorDiv(x), cy = FloorDiv(y), cz = FloorDiv(z);
    const int lx = x - cx * CHUNK_SIZE, ly = y - cy * CHUNK_SIZE, lz = z - cz * CHUNK_SIZE;
    const bool interior = lx > 0 && lx < CHUNK_SIZE - 1 &&
                          ly > 0 && ly < CHUNK_SIZE - 1 &&
                          lz > 0 && lz < CHUNK_SIZE - 1;
    if (interior)
    {
        // The whole 3x3x3 neighborhood lives in one chunk: scan it directly
        const Chunk* chunk = FindChunk(cx, cy, cz);
        if (chunk == nullptr)
            return false;
        for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz)
                for (int dx = -1; dx <= 1; ++dx)
                    if (Classify(chunk->cells[LocalIndex(lx + dx, ly + dy, lz + dz)]) != CellState::Free)
                        return false;
        return true;
    }
    for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz)
            for (int dx = -1; dx <= 1; ++dx)
                if (!IsFree(x + dx, y + dy, z + dz))
                    return false;
    return true;
}

int VoxelMap::CountUnknownNeighbors(int x, int y, int z) const
{
    int count = 0;
    count += Get(x + 1, y, z) == CellState::Unknown;
    count += Get(x - 1, y, z) == CellState::Unknown;
    count += Get(x, y + 1, z) == CellState::Unknown;
    count += Get(x, y - 1, z) == CellState::Unknown;
    count += Get(x, y, z + 1) == CellState::Unknown;
    count += Get(x, y, z - 1) == CellState::Unknown;
    return count;
}

void VoxelMap::Integrate(int x, int y, int z, int delta)
{
    Chunk& chunk = GetOrCreateChunk(FloorDiv(x), FloorDiv(y), FloorDiv(z));
    int8_t& cell = chunk.cells[LocalIndexOf(x, y, z)];

    const CellState oldState = Classify(cell);
    int value = static_cast<int>(cell) + delta;
    value = value < LOGODDS_MIN ? LOGODDS_MIN : (value > LOGODDS_MAX ? LOGODDS_MAX : value);
    cell = static_cast<int8_t>(value);
    const CellState newState = Classify(cell);

    if (oldState == newState)
        return;

    if (oldState == CellState::Free) --m_freeCount;
    if (oldState == CellState::Occupied) --m_occupiedCount;
    if (newState == CellState::Free) ++m_freeCount;
    if (newState == CellState::Occupied) ++m_occupiedCount;

    // Meshes depend on classification only, so mark dirty on transitions
    MarkDirtyAround(x, y, z);
}

void VoxelMap::MarkDirtyAround(int x, int y, int z)
{
    // The cell's own chunk, plus neighbor chunks if the cell sits on a border
    // (their meshes depend on this cell's state for face culling).
    const int cx = FloorDiv(x), cy = FloorDiv(y), cz = FloorDiv(z);
    m_dirty.insert(PackKey(cx, cy, cz));

    const int lx = x - cx * CHUNK_SIZE;
    const int ly = y - cy * CHUNK_SIZE;
    const int lz = z - cz * CHUNK_SIZE;
    if (lx == 0) m_dirty.insert(PackKey(cx - 1, cy, cz));
    if (lx == CHUNK_SIZE - 1) m_dirty.insert(PackKey(cx + 1, cy, cz));
    if (ly == 0) m_dirty.insert(PackKey(cx, cy - 1, cz));
    if (ly == CHUNK_SIZE - 1) m_dirty.insert(PackKey(cx, cy + 1, cz));
    if (lz == 0) m_dirty.insert(PackKey(cx, cy, cz - 1));
    if (lz == CHUNK_SIZE - 1) m_dirty.insert(PackKey(cx, cy, cz + 1));
}

void VoxelMap::Clear()
{
    m_chunks.clear();
    m_dirty.clear();
    m_freeCount = 0;
    m_occupiedCount = 0;
    m_cachedKey = ~0ull;
    m_cachedChunk = nullptr;
}

float VoxelMap::OccludedDistance(const Vec3& origin, const Vec3& dir, float maxDist) const
{
    for (VoxelDda dda(origin, dir); dda.EnterT() <= maxDist; dda.Step())
        if (Get(dda.X(), dda.Y(), dda.Z()) == CellState::Occupied)
            return dda.EnterT();
    return maxDist;
}
