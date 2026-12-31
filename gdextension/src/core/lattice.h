#pragma once

#include "core/common/vec3.h"
#include "core/elements/beam.h"
#include "core/elements/triangle.h"

#include <vector>

// Points with masses connected by beams
struct Lattice {
	std::vector<Vec3> position; // Offset from origin
	std::vector<Vec3> velocity;

	std::vector<Vec3> force;     // Zeroed each step
	std::vector<float> inv_mass; // 1 / mass
	std::vector<float> grip;
	std::vector<uint8_t> skinned; // Nodes that are part of a triangle

	std::vector<float> surface; // Scales each node's drag
	std::vector<float> volume;  // Scales how much each node floats

	std::vector<Beam> beams;
	std::vector<Triangle> triangles;

	// Used when cores share a body
	std::vector<Vec3> pulls;
	std::vector<int32_t> first_end;
	std::vector<int32_t> ends;

	float floor_push = 0.0f;

	double origin[3] = {0.0, 0.0, 0.0};

	int add_node(double x, double y, double z, float mass); // Returns node index
	int add_beam(int a, int b, float spring, float damp);   // Returns beam index
	int add_triangle(int a, int b, int c);

	Vec3 to_local(double x, double y, double z) const;
	void recentre(); // Keeps floats precise
};