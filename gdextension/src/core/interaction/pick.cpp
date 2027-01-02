#include "core/interaction/pick.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
bool closer_hit(Vec3 point, Vec3 from, Vec3 direction, float radius, float &nearest) {
	const float along = dot(point - from, direction);
	if (along <= 0.0f || along >= nearest)
		return false;

	if (length(point - (from + direction * along)) >= radius)
		return false;

	nearest = along;
	return true;
}

float closest_share(Vec3 start, Vec3 edge, Vec3 from, Vec3 direction) {
	const Vec3 offset = from - start;

	const float slope = dot(direction, edge);
	const float spread = dot(edge, edge) - slope * slope;

	if (spread <= MIN_LENGTH * MIN_LENGTH)
		return 0.0f;

	const float share = (dot(edge, offset) - slope * dot(direction, offset)) / spread;
	return std::clamp(share, 0.0f, 1.0f);
}
} // namespace

int pick(const Lattice &lattice, Vec3 from, Vec3 direction, float radius) {
	int found = -1;
	float nearest = INFINITY;

	for (size_t i = 0; i < lattice.position.size(); i++)
		if (closer_hit(lattice.position[i], from, direction, radius, nearest))
			found = static_cast<int>(i);

	if (found >= 0)
		return found;

	for (const Beam &beam : lattice.beams) {
		if (beam.broken)
			continue;

		const Vec3 start = lattice.position[beam.a];
		const Vec3 edge = lattice.position[beam.b] - start;
		const float share = closest_share(start, edge, from, direction);

		if (closer_hit(start + edge * share, from, direction, radius, nearest))
			found = share < 0.5f ? beam.a : beam.b;
	}

	return found;
}
