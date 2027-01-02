#pragma once

#include "core/elements/beam.h"

#include <cstdint>
#include <vector>

// Surface piece between 3 nodes
struct Triangle {
	int32_t a;
	int32_t b;
	int32_t c;

	int32_t edges[3] = {-1, -1, -1}; // Beam on each side

	float shortest = 0.0f; // Shortest side length at start
};

// True if any side beam broke
inline bool is_torn(const Triangle &triangle, const std::vector<Beam> &beams) {
	for (const int32_t edge : triangle.edges)
		if (edge >= 0 && beams[edge].broken)
			return true;

	return false;
}
