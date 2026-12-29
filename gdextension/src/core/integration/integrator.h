#pragma once

#include "core/collision/colliders.h"
#include "core/collision/floor.h"

#include "core/lattice.h"

void accelerate(Lattice &lattice); // Add forces and gravity to speed

// Moves the nodes
void integrate(Lattice &lattice, const Floor &floor, const Colliders &colliders);