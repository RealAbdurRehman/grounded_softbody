#pragma once

#include "core/collision/colliders.h"
#include "core/collision/floor.h"

#include "core/lattice.h"

// Moves the nodes
void integrate(Lattice &lattice, const Floor &floor, const Colliders &colliders);