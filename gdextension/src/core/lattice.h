#pragma once

#include "vec3.h"

#include <cstdint>
#include <vector>

// Damped spring between two nodes
struct Beam {
	int32_t a;
	int32_t b;

	float rest;   // Natural length
	float spring; // Stiffness
	float damp;

	float peak = 0.0f; // Strongest recent force
};

// Points with masses connected by beams.
struct Lattice {
	static constexpr double STEP = 0.0005; // 2000 steps per second

	std::vector<Vec3> position; // Offset from origin
	std::vector<Vec3> velocity;

	std::vector<Vec3> force;     // Zeroed each step
	std::vector<float> inv_mass; // 1 / mass

	std::vector<Beam> beams;

	double origin[3] = {0.0, 0.0, 0.0};
	double pending = 0.0; // Accumulated time waiting to be simulated

	float floor_height = 0.0f;
	float friction = 1.0f;

	bool exploded = false;

	int add_node(double x, double y, double z, float mass); // Returns node index
	int add_beam(int a, int b, float spring, float damp);   // Returns beam index

	int advance(double delta);
	float stability() const; // > 1 means too stiff

  private:
	void step();
	void check_speeds(); // Catches blow ups
	void recentre();     // Keeps floats precise
};