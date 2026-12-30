#pragma once

#include "core/collision/bodies.h"
#include "core/collision/colliders.h"
#include "core/collision/floor.h"

#include "core/lattice.h"

void accelerate(Lattice &lattice); // Adds forces and gravity to speed

// Moves the nodes
void integrate(Lattice &lattice, const Floor &floor, const Colliders &colliders, Bodies &bodies);