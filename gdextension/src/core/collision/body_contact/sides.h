#pragma once

#include "core/lattice.h"

#include <cstdint>

// Lets joined nodes decide a node's side
float node_side(const Lattice &nodes, int32_t node, Vec3 shift, Vec3 corner, Vec3 face, float side);

// True if two edges already passed each other
bool edges_crossed(const Lattice &mine, const Lattice &theirs, Vec3 shift, const int32_t *a,
                   const int32_t *b, Vec3 p, Vec3 q, Vec3 normal);
