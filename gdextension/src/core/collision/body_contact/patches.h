#pragma once

#include "core/lattice.h"

#include <cstdint>
#include <vector>

struct Patches {
	struct Box {
		Vec3 low;
		Vec3 high;

		bool overlaps(const Box &other, float gap) const {
			return low.x - gap <= other.high.x && high.x + gap >= other.low.x &&
			       low.y - gap <= other.high.y && high.y + gap >= other.low.y &&
			       low.z - gap <= other.high.z && high.z + gap >= other.low.z;
		}

		float apart_by(const Box &other) const {
			return length(highest_of(highest_of(low - other.high, other.low - high), {}));
		}
	};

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

	struct Motion {
		Vec3 moved;
		Vec3 coming;

		float spread;
	};

	std::vector<Patch> all;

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

	bool stale(const Lattice &lattice) const;
	void cut(const Lattice &lattice); // Groups nearby nodes, triangles and edges

	// Updates each group's box and movement
	bool follow(const Lattice &lattice, Vec3 shift, Vec3 turn, Vec3 wound, float stretch);

	// Measures how the whole body moved
	bool drift(const Lattice &lattice, Vec3 since, Vec3 turn, Motion &found) const;

	// True while an edge still has a triangle
	bool whole(const Lattice &lattice, int32_t edge) const;
};

struct PatchSide {
	const Patches &body;
	const Patches::Patch &patch;

	const Lattice &lattice;
	Vec3 at;
};

struct Search {
	float radius;
	float margin;
	float travel;

	int32_t tick;
	bool own;
};
