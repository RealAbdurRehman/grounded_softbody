#pragma once

#include "core/collision/bodies.h"
#include "core/collision/colliders.h"
#include "core/collision/floor.h"
#include "core/collision/self_collision.h"
#include "core/collision/skin.h"

#include "core/ground/soft_ground.h"

#include "core/interaction/grab.h"

#include "core/lattice.h"

// Runs the simulation
struct Solver {
	Floor floor;
	Colliders colliders;
	Bodies bodies;
	SelfCollision self_collision;
	Skin skin;

	SoftGround soft_ground;

	Grab grab;

	double pending = 0.0; // Accumulated time waiting to be simulated
	bool exploded = false;

	int advance(Lattice &lattice, double delta);

  private:
	void step(Lattice &lattice);
};