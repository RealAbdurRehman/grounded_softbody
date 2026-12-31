#pragma once

#include "core/collision/node_contact.h"
#include "core/lattice.h"

#include <cstdint>
#include <vector>

// Stops two bodies going into each other
struct BodyContact {
	void resolve(Lattice &mine, Lattice &theirs, float radius);

  private:
	struct Edge {
		int32_t a;
		int32_t b;
		int32_t beam;

		float shortest;

		Vec3 low;
		Vec3 high;
	};

	// One edge from each body
	struct Cross {
		int32_t mine[2];
		int32_t theirs[2];
		int32_t beam[2];

		float thickness;
		float wake;

		int32_t seen;
		Vec3 side; // Which way the edges were apart
	};

	NodeContact on_mine;
	NodeContact on_theirs;

	struct Rim {
		int32_t a;
		int32_t b;

		int32_t triangle;
		int32_t side;
	};

	std::vector<Cross> crosses;
	std::vector<Cross> recent;

	std::vector<Rim> my_rims;
	std::vector<Rim> their_rims;

	std::vector<Edge> my_edges;
	std::vector<Edge> their_edges;

	std::vector<int32_t> hot;

	int32_t tick = 0;

	void list(const Lattice &mine, const Lattice &theirs, Vec3 shift, float radius);
	bool touch(Lattice &mine, Lattice &theirs, Vec3 shift, Cross &pair) const;
};