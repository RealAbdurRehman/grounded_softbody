#pragma once

#include "core/lattice.h"

#include <cstdint>

// One node near one triangle
struct NodePair {
	int32_t node;
	int32_t triangle;

	float wake; // Movement needed before rechecking
	int32_t seen;

	float side; // Front or back of the triangle
};

// Stops nodes crossing a body's triangles
bool push_node(Lattice &nodes, Lattice &faces, Vec3 shift, NodePair &pair, float radius,
               float moving, int32_t tick);