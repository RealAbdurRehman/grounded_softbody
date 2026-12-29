#pragma once

#include "core/collision/colliders.h"
#include "core/collision/floor.h"

#include "core/interaction/grab.h"

#include "core/lattice.h"

// Runs the simulation
struct Solver {
	Floor floor;
	Colliders colliders;

	Grab grab;

	double pending = 0.0; // Accumulated time waiting to be simulated
	bool exploded = false;

	int advance(Lattice &lattice, double delta);

  private:
	void step(Lattice &lattice) const;
};