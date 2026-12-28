#pragma once

#include "core/collision/floor.h"
#include "core/lattice.h"

// Drags a node
struct Grab {
	int node = -1; // -1 means none
	double target[3] = {0.0, 0.0, 0.0};

	float spring = 0.0f;
	float damp = 0.0f;
	float limit = 0.0f;

	void hold(const Lattice &lattice, int index, double x, double y, double z);
	void release();

	void apply(Lattice &lattice, const Floor &floor) const;
};