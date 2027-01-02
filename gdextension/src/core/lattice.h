#pragma once

#include "core/common/float4.h"
#include "core/common/vec3.h"

#include "core/elements/beam.h"
#include "core/elements/triangle.h"

#include <vector>

// Nodes moving as one object
struct Solid {
	float mass = 0.0f;

	Vec3 centre;
	Vec3 drift;
	Vec3 spin;

	Vec3 turn_x;
	Vec3 turn_y;
	Vec3 turn_z;

	float turning = 0.0f;
	float moving = 0.0f;
};

// Nodes still joined by beams
struct Piece {
	int32_t first = 0;
	int32_t size = 0;

	float mass = 0.0f;
	float push = 0.0f;

	float brake = 0.0f;

	Vec3 centre;
	Vec3 slide;
	Vec3 spin;
};

// Points with masses connected by beams
struct Lattice {
	std::vector<Vec3> position; // Offset from origin
	std::vector<Vec3> velocity;
	std::vector<Vec3> shifted; // Moved by contact this step

	std::vector<Vec3> force;     // Zeroed each step
	std::vector<float> inv_mass; // 1 / mass
	std::vector<float> grip;
	std::vector<uint8_t> skinned; // Nodes that are part of a triangle

	std::vector<float> surface; // Scales each node's drag
	std::vector<float> volume;  // Scales how much each node floats

	std::vector<uint8_t> fixed;          // Held in place
	std::vector<uint8_t> no_ground;      // Asked to ignore the ground
	std::vector<uint8_t> through_ground; // Ignoring ground right now

	std::vector<Beam> beams;
	std::vector<Triangle> triangles;

	// Used when cores share a body
	std::vector<Vec3> pulls;
	std::vector<int32_t> first_end;
	std::vector<int32_t> ends;

	std::vector<Float4> packed_position; // Copies that load faster
	std::vector<Float4> packed_velocity;

	std::vector<Float4> packed_force;

	std::vector<Piece> pieces;
	std::vector<int32_t> piece_of;
	std::vector<int32_t> piece_nodes;

	size_t seen_changes = 0; // Beams added or broken so far
	int unmeasured = 0;      // Steps since pieces were measured

	double origin[3] = {0.0, 0.0, 0.0};

	int add_node(double x, double y, double z, float mass); // Returns node index
	int add_beam(int a, int b, float spring, float damp);   // Returns beam index
	int add_triangle(int a, int b, int c);

	void find_pieces(); // Finds which nodes are still joined
	void list_ends();
	Solid solid_of(const int32_t *nodes, int count) const; // Weight and motion of some nodes

	Vec3 to_local(double x, double y, double z) const;
	void recentre(); // Keeps floats precise

	// How much a push moves a node
	float give(size_t node) const {
		return fixed[node] ? 0.0f : inv_mass[node];
	}

	// Moves a node without giving it speed
	void shift(size_t node, Vec3 by) {
		position[node] = position[node] + by;
		shifted[node] = shifted[node] + by;
	}
};
