#pragma once

#include "core/lattice.h"

#include <cstdint>
#include <vector>

// Stops nodes crossing the body's triangles
struct SelfCollision {
	void resolve(Lattice &lattice, float radius, float friction);

  private:
	// One node near one triangle
	struct Pair {
		int32_t node;
		int32_t triangle;

		float wake; // Movement needed before rechecking
		int32_t seen;

		float side; // Front or back of the triangle
	};

	struct Frame {
		Vec3 centre;

		Vec3 x;
		Vec3 y;
		Vec3 z;

		Vec3 local(Vec3 p) const;
	};

	std::vector<Pair> pairs;
	std::vector<Pair> recent;

	std::vector<Vec3> home; // Node positions at last listing
	std::vector<Vec3> last;

	std::vector<float> travel;
	std::vector<float> ahead;

	std::vector<float> face_travel;
	std::vector<float> face_ahead;

	std::vector<int32_t> hot; // Pairs touching this step

	std::vector<int32_t> cell_start;
	std::vector<int32_t> cell_nodes;

	int32_t anchors[3] = {0, 0, 0}; // 3 nodes that track body rotation
	int32_t tick = 0;

	size_t built_triangles = 0;
	float built_radius = 0.0f;

	Frame frame_at(const Lattice &lattice, Vec3 centre, float time) const;
	float measure(const Lattice &lattice); // Furthest any node moved

	bool rebuild(const Lattice &lattice, float radius); // Finds nodes near each triangle
	bool touch(Lattice &lattice, Pair &pair, float radius, float friction,
	           float moving) const; // Pushes node and triangle apart
};