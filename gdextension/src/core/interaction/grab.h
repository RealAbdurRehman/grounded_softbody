#pragma once

#include "core/collision/colliders.h"
#include "core/lattice.h"

#include <stdint.h>
#include <vector>

// Drags a node
struct Grab {
	int node = -1; // -1 means none
	double target[3] = {0.0, 0.0, 0.0};

	float spring = 0.0f;
	float damp = 0.0f;
	float limit = 0.0f;

	std::vector<int32_t> piece;
	Vec3 arm;

	void hold(const Lattice &lattice, int index, double x, double y, double z, bool rip);
	void release();

	void apply(Lattice &lattice, const Colliders &colliders);

  private:
	void carry(Lattice &lattice, Vec3 goal);
};