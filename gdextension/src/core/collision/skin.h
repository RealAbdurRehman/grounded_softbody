#pragma once

#include "core/collision/bodies.h"
#include "core/collision/colliders.h"
#include "core/lattice.h"

#include <stdint.h>
#include <vector>

// Stops objects poking between nodes
struct Skin {
	void gather(const Lattice &lattice, const Colliders &colliders, Bodies &bodies,
	            float seconds); // Finds triangles near each shape
	void push(Lattice &lattice, float friction);

  private:
	struct Side {
		int32_t a;
		int32_t b;
		int32_t beam;

		float shortest;
	};

	struct Near {
		const Shape *shape;
		Body *body;
		Vec3 centre;

		std::vector<int32_t> triangles;
		std::vector<Side> sides;
	};

	struct Spot {
		int32_t node[3];
		float share[3];
	};

	std::vector<Near> near;
	size_t count = 0;

	std::vector<Edge> edges;

	float radius = 0.0f;
	float tick = 0.0f;

	void add(const Lattice &lattice, const Shape &shape, Body *body, Vec3 centre);
	static void place(const Near &other, Vec3 &centre, Axes &turn);

	void touch_corner(Lattice &lattice, const Near &other, const Axes &turn, Vec3 centre,
	                  const Corner &corner,
	                  float friction) const; // A shape's corner against a triangle
	void touch_side(Lattice &lattice, const Near &other, const Axes &turn, Vec3 centre,
	                const Side &side, float friction) const; // A shape's edge against a beam

	void press(Lattice &lattice, Body *body, const Spot &spot, Vec3 normal, float depth,
	           float friction) const; // Shares push between nodes and object
};