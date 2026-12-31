#pragma once

#include "core/collision/bodies.h"
#include "core/collision/body_contact.h"
#include "core/collision/colliders.h"
#include "core/collision/floor.h"
#include "core/collision/node_contact.h"
#include "core/collision/skin.h"

#include "core/ground/soft_ground.h"

#include "core/interaction/grab.h"

#include "core/lattice.h"

#include <map>

// Runs the simulation
struct Solver {
	Floor floor;
	Colliders colliders;
	Bodies bodies;
	NodeContact self_contact;
	Skin skin;

	SoftGround soft_ground;

	Grab grab;

	std::map<uint64_t, BodyContact> touching;
	uint64_t id = next_id();

	double pending = 0.0; // Accumulated time waiting to be simulated
	bool exploded = false;

	int advance(Lattice &lattice, double delta);

	void start(Lattice &lattice, float seconds);
	void press(Lattice &lattice);
	void move(Lattice &lattice);
	void finish(Lattice &lattice);

  private:
	static uint64_t next_id();
};