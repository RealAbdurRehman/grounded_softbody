#pragma once

#include "core/collision/node_contact.h"
#include "core/lattice.h"

#include <cstdint>
#include <utility>
#include <vector>

// Stops two bodies going into each other or themselves
struct BodyContact {
	void resolve(Lattice &mine, Lattice &theirs, float radius);

  private:
	struct Rim {
		int32_t a;
		int32_t b;

		int32_t triangle;
		int32_t side;
	};

	struct Edge {
		int32_t a;
		int32_t b;

		int32_t first;
		int32_t count;
	};

	struct Span {
		int32_t first = 0;
		int32_t last = 0;
	};

	struct Box {
		Vec3 low;
		Vec3 high;
	};

	struct Patch {
		Span nodes;
		Span tested;

		Span faces;
		Span edges;

		Box now;
		Box room;

		Vec3 middle;
		Vec3 moved;
		Vec3 coming;

		Vec3 next_middle;
		Vec3 next_moved;
		Vec3 next_coming;

		float moved_spread = 0.0f;
		float coming_spread = 0.0f;
	};

	struct Surface {
		std::vector<Patch> patches;

		std::vector<int32_t> nodes;
		std::vector<int32_t> tested;
		std::vector<int32_t> faces;

		std::vector<Edge> edges;
		std::vector<Rim> rims;

		std::vector<Vec3> last;
		std::vector<Vec3> moved;
		std::vector<Vec3> coming;

		double origin[3] = {0.0, 0.0, 0.0};
		Vec3 slid;

		Vec3 centre;
		float span = 0.0f;

		size_t triangles = 0;
		size_t pieces = 0;
	};

	// One edge from each body
	struct Cross {
		int32_t mine[2];
		int32_t theirs[2];
		int32_t edge[2];

		float thickness;
		float wake;

		int32_t seen;
		Vec3 side; // Which way the edges were apart
	};

	struct Near {
		int32_t mine;
		int32_t theirs;

		float travel = 0.0f;
		float listed = 0.0f;

		float margin = -1.0f;
		float next = 0.0f;

		float wake[3] = {0.0f, 0.0f, 0.0f};

		std::vector<NodePair> on_mine;
		std::vector<NodePair> on_theirs;
		std::vector<Cross> crosses;
	};

	Surface my_surface;
	Surface their_surface;

	std::vector<Near> near;
	std::vector<int32_t> due;

	std::vector<std::pair<int32_t, int32_t>> hot; // Pairs touching this step

	std::vector<NodePair> old_on_mine;
	std::vector<NodePair> old_on_theirs;
	std::vector<Cross> old_crosses;

	Vec3 turn;
	Vec3 wound;

	float slack = 0.0f;
	float spare = 0.0f;

	int32_t tick = 0;
	int32_t spun_at = 0;

	int32_t checked = 0;
	int32_t checked_over = 1;
	float stretch = 1.0f;

	bool own = false;

	bool stale(const Surface &surface, const Lattice &lattice) const;
	bool quiet(const Lattice &mine, const Lattice &theirs, Vec3 shift) const;
	void group(Surface &surface, const Lattice &lattice) const;
	bool whole(const Surface &surface, const Lattice &lattice, int32_t edge) const;
	bool track(Surface &surface, const Lattice &lattice, Vec3 shift) const;

	void keep();
	void pair_up(float radius);
	void list(Near &pair, const Lattice &mine, const Lattice &theirs, Vec3 shift,
	          float radius) const;

	bool touch(Lattice &mine, Lattice &theirs, Vec3 shift, Cross &pair) const;
};