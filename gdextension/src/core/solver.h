#pragma once

#include "core/collision/floor.h"
#include "core/lattice.h"

struct Solver {
	Floor floor;

	double pending = 0.0; // Accumulated time waiting to be simulated
	bool exploded = false;

	int advance(Lattice &lattice, double delta);

  private:
	void step(Lattice &lattice) const;
};