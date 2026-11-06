#pragma once
#include "Math.h"
#include "Config.h"
#include <cstdint>
#include <span>
#include <vector>

// Greedy meshing shared by the observed-map renderer and the ground-truth
// renderer. Coplanar visible faces with the same normal are merged into
// maximal rectangles (Lysenko-style sweep), which collapses flat walls and
// floors into a handful of large quads instead of thousands of unit faces.
//
// Input is a padded occupancy buffer: the chunk itself plus a one-cell
// border from neighboring chunks, so faces on chunk boundaries are culled
// correctly. Vertex format stays position(3), normal(3), uv(2); the uv of
// a merged quad spans (0,0)..(w,h) in voxel units, and the fragment shaders
// use fract(uv) to keep drawing the per-voxel grid on merged surfaces.
// Triangles wind counter-clockwise around the face normal, so the
// renderers can cull back faces.

constexpr int PADDED_SIZE = CHUNK_SIZE + 2;
constexpr size_t PADDED_CELLS = static_cast<size_t>(PADDED_SIZE) * PADDED_SIZE * PADDED_SIZE;
constexpr int MESH_VERTEX_FLOATS = 8;

// x, y, z in [-1, CHUNK_SIZE]
[[nodiscard]] constexpr int PaddedIndex(int x, int y, int z)
{
    return ((y + 1) * PADDED_SIZE + (z + 1)) * PADDED_SIZE + (x + 1);
}

// Appends the chunk's visible faces to outVerts (which is not cleared)
void GreedyMeshChunk(std::span<const uint8_t, PADDED_CELLS> paddedSolid, const Vec3& chunkOrigin,
                     std::vector<float>& outVerts);
