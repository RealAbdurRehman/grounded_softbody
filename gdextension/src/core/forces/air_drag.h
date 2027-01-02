#pragma once

#include "core/lattice.h"

#include <vector>

// Air pushing on outer triangles
struct AirDrag {
	float coefficient = 1.0f;

	void apply(Lattice &lattice); // Adds push to each node

  private:
	std::vector<Vec3> pushes; // Last push on each node
	int age = 0;              // Steps since last measure

	void measure(const Lattice &lattice); // Works out the pushes
};
