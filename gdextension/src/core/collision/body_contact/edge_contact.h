#pragma once

#include "core/collision/body_contact/patches.h"

#include <cstdint>
#include <vector>

// One edge from each body
struct EdgePair {
	int32_t mine[2];
	int32_t theirs[2];
	int32_t edge[2];

	float thickness;
	float wake;

	int32_t seen;
	Vec3 side; // Which way the edges were apart
};

// Lists edges that could touch
void find_edge_pairs(const PatchSide &mine, const PatchSide &theirs, const Search &search,
                     bool same_patch, const std::vector<EdgePair> &before,
                     const std::vector<EdgePair> &kept, std::vector<EdgePair> &found);

// Pushes two edges apart
bool push_edge(Lattice &mine, Lattice &theirs, Vec3 shift, EdgePair &pair, Vec3 &given,
               const Patches &my_patches, const Patches &their_patches, int32_t tick);
