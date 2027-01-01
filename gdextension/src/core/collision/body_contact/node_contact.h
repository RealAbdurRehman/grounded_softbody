#pragma once

#include "core/collision/body_contact/patches.h"

#include <cstdint>
#include <vector>

// One node near one triangle
struct NodePair {
	int32_t node;
	int32_t triangle;

	float wake; // Movement needed before rechecking
	int32_t seen;

	float side; // Front or back of the triangle
};

void find_node_pairs(const PatchSide &nodes, const PatchSide &faces, const Search &search,
                     const std::vector<NodePair> &before, const std::vector<NodePair> &kept,
                     std::vector<NodePair> &found);

// Stops nodes crossing a body's triangles
bool push_node(Lattice &nodes, Lattice &faces, Vec3 shift, NodePair &pair, float radius,
               float moving, int32_t tick);