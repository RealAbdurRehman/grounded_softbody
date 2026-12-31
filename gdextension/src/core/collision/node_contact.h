#pragma once

#include "core/lattice.h"

#include <cstdint>
#include <vector>

// Stops nodes crossing a body's triangles
struct NodeContact {
	bool resolve(Lattice &nodes, Lattice &faces, float radius);

	bool relisted = false;
	float margin = 0.0f;

	float ahead_of(int32_t point) const {
		return ahead[point];
	}

	float travel_of(int32_t point) const {
		return travel[point];
	}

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

	Lattice *from = nullptr; // Body with the nodes
	Lattice *onto = nullptr; // Body with the triangles

	Vec3 shift;
	int32_t first = 0;

	std::vector<Pair> pairs;
	std::vector<Pair> recent;

	std::vector<Vec3> home; // Node positions at last listing
	std::vector<Vec3> last;

	std::vector<float> travel;
	std::vector<float> ahead;

	std::vector<float> face_travel;
	std::vector<float> face_ahead;

	std::vector<int32_t> hot; // Pairs touching this step

	std::vector<uint8_t> listed;
	std::vector<int32_t> near;

	std::vector<int32_t> cell_start;
	std::vector<int32_t> cell_nodes;

	int32_t anchors[3] = {0, 0, 0}; // 3 nodes that track body rotation
	int32_t tick = 0;

	size_t built_triangles = 0;
	float built_radius = 0.0f;

	float pad = 0.0f;

	bool own() const {
		return from == onto;
	}

	Vec3 node_at(int32_t node) const {
		return own() ? from->position[node] : from->position[node] + shift;
	}

	Vec3 point_at(int32_t point) const;
	Vec3 speed_at(int32_t point) const;

	Frame frame_at(Vec3 centre, float time) const;
	bool measure(); // Has anything moved enough to relist

	bool rebuild(float radius);                               // Finds nodes near each triangle
	bool touch(Pair &pair, float radius, float moving) const; // Pushes node and triangle apart
};