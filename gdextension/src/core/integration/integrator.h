#pragma once

#include "core/collision/floor.h"
#include "core/lattice.h"

// Moves the nodes
void integrate(Lattice &lattice, const Floor &floor);