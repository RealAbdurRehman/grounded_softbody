#pragma once

#include "core/collision/bodies.h"
#include "core/collision/colliders.h"
#include "core/collision/skin.h"

#include "core/collision/body_contact/body_contact.h"

#include "core/forces/air_drag.h"

#include "core/ground/soft_ground.h"

#include "core/interaction/grab.h"

#include "core/lattice.h"

#include <map>

// Runs the simulation
struct Solver {
	Colliders colliders;
	Bodies bodies;
	BodyContact self_contact;
	Skin skin;

	SoftGround soft_ground;

	Grab grab;

	AirDrag air_drag;

	std::map<uint64_t, BodyContact> touching;
	uint64_t id = next_id();

	double pending = 0.0; // Accumulated time waiting to be simulated
	bool exploded = false;

	bool placed = false;

	bool asleep = false; // Softbody is skipped until something wakes it
	double still = 0.0;  // Seconds spent still

	double rest_low[3] = {0.0, 0.0, 0.0}; // Where the body came to rest
	double rest_high[3] = {0.0, 0.0, 0.0};

	size_t company = 0; // How many bodies the body fell asleep with

	int advance(Lattice &lattice, double delta);

	void start(Lattice &lattice, float seconds);
	void press(Lattice &lattice);
	void move(Lattice &lattice);
	void finish(Lattice &lattice);

  private:
	static uint64_t next_id();
};
