#pragma once

#include "core/lattice.h"

// Returns node under the mouse or -1
int pick(const Lattice &lattice, Vec3 from, Vec3 direction, float radius);
