#include "core/collision/colliders.h"

#include "core/collision/contact.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float GATHER_SLACK = 0.5f;
} // namespace

void Colliders::gather(const Lattice &lattice, const Floor &floor, float seconds) {
	near.clear();
	if (shapes.empty() || lattice.position.empty())
		return;

	Vec3 low = lattice.position[0];
	Vec3 high = low;
	float fastest = 0.0f;

	for (size_t i = 0; i < lattice.position.size(); i++) {
		const Vec3 p = lattice.position[i];
		low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
		high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
		fastest = std::max(fastest, dot(lattice.velocity[i], lattice.velocity[i]));
	}

	const float slack = radius + std::sqrt(fastest) * seconds + GATHER_SLACK;
	const float floor_y = static_cast<float>(floor.height - lattice.origin[1]);

	for (const Shape &shape : shapes) {
		const Vec3 centre = lattice.to_local(shape.centre[0], shape.centre[1], shape.centre[2]);
		const Vec3 reach = shape.reach + Vec3{slack, slack, slack};

		if (centre.y + shape.reach.y + radius <= floor_y + MIN_LENGTH)
			continue;

		if (centre.x - reach.x > high.x || centre.x + reach.x < low.x ||
		    centre.y - reach.y > high.y || centre.y + reach.y < low.y ||
		    centre.z - reach.z > high.z || centre.z + reach.z < low.z)
			continue;

		near.push_back({&shape, centre});
	}
}

bool Colliders::collide(Vec3 &v, Vec3 position, float friction) const {
	bool held = false;

	for (const Near &other : near) {
		const Vec3 offset = position + v * DT - other.centre;
		const Vec3 reach = other.shape->reach;

		if (std::fabs(offset.x) >= reach.x + radius || std::fabs(offset.y) >= reach.y + radius ||
		    std::fabs(offset.z) >= reach.z + radius)
			continue;

		Vec3 normal;
		const float distance = surface_distance(*other.shape, offset, radius, normal);

		if (distance >= radius)
			continue;

		const float depth = radius - distance + dot(v, normal) * DT;
		held |= contact(v, normal, depth, friction);
	}

	return held;
}
