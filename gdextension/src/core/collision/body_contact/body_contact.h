#pragma once

#include "core/collision/body_contact/edge_contact.h"
#include "core/collision/body_contact/node_contact.h"
#include "core/collision/body_contact/patches.h"
#include "core/lattice.h"

#include <cstdint>
#include <vector>

// Stops two bodies going into each other or themselves
struct BodyContact {
	void resolve(Lattice &mine, Lattice &theirs, float radius);

  private:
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

		std::vector<EdgePair> edges;
	};

	// Two parts touching this step
	struct Touch {
		int32_t near;
		int32_t index;

		Vec3 given; // Push already given
	};

	Patches my_patches;
	Patches their_patches;

	std::vector<Near> near;
	std::vector<int32_t> due;

	std::vector<Touch> hot; // Pairs touching this step

	std::vector<NodePair> old_on_mine;
	std::vector<NodePair> old_on_theirs;
	std::vector<EdgePair> old_edges;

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

	const Patches &other() const;
	bool quiet(const Lattice &mine, const Lattice &theirs, Vec3 shift) const;

	void measure_spin(const Lattice &mine);
	void keep();
	void pair_up(float radius);

	void relist(const Lattice &mine, const Lattice &theirs, Vec3 shift, float radius);
	void list(Near &pair, const Lattice &mine, const Lattice &theirs, Vec3 shift,
	          float radius) const;

	void push_nodes(Lattice &nodes, Lattice &faces, Vec3 offset, std::vector<NodePair> Near::*close,
	                int which, float radius);
	void push_edges(Lattice &mine, Lattice &theirs, Vec3 shift);

	void set_slack();
};
