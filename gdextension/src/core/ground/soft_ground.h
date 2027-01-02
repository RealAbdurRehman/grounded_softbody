#pragma once

#include "core/collision/colliders.h"
#include "core/lattice.h"

#include <cstdint>
#include <vector>

struct SoftGround {
	void push(Lattice &lattice, const Colliders &colliders); // Holds sunken nodes up
	void slow(Lattice &lattice);                             // Slows and grips sunken nodes

  private:
	struct Node {
		const Colliders::Near *patch = nullptr;

		float depth = 0.0f;
		float wet = 0.0f;
		float lift = 0.0f;

		Vec3 drag;
	};

	struct Wetted {
		Vec3 face;
		Vec3 sunk;
	};

	struct Piece {
		Vec3 face;

		float area = 0.0f;
		float shallowest = 1e9f;

		bool spills = false;
	};

	std::vector<Node> nodes;
	std::vector<Wetted> wetted;

	std::vector<int32_t> joined;
	std::vector<Piece> pieces;

	bool busy = false;

	void find_nodes(const Lattice &lattice, const std::vector<Colliders::Near> &patches,
	                float radius);            // Finds which nodes are in soft ground
	void find_pieces(const Lattice &lattice); // Groups nodes joined into one body
	int32_t piece_of(int32_t node);

	void push_skin(Lattice &lattice, float radius);
	void push_loose(Lattice &lattice, float radius);

	void hold_up(Lattice &lattice);         // Stops nodes without throwing them up
	void drag_skin(const Lattice &lattice); // Water pushing on faces moving into it
};
