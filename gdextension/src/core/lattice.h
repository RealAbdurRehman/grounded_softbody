#pragma once

#include "vec3.h"

#include <cstdint>
#include <vector>

struct Beam {
	int32_t a;
	int32_t b;

	float rest;
	float spring;
	float damp;
};

struct Lattice {
	static constexpr double STEP = 0.0005;

	std::vector<Vec3> position;
	std::vector<Vec3> velocity;

	std::vector<Vec3> force;
	std::vector<float> inv_mass;

	std::vector<Beam> beams;

	double origin[3] = {0.0, 0.0, 0.0};
	double pending = 0.0;

	float floor_height = 0.0f;
	float friction = 1.0f;

	bool exploded = false;

	int add_node(double x, double y, double z, float mass);
	int add_beam(int a, int b, float spring, float damp);

	int advance(double delta);
	float stability() const;

  private:
	void step();
	void check_speeds();
	void recentre();
};