#include "core/collision/colliders.h"

#include "core/collision/contact.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float GATHER_SLACK = 0.5f;

constexpr float FLUSH = 0.02f;
constexpr float LEVEL = 0.999f;

bool paints_floor(const Shape &shape, float above) {
	return shape.own_grip && shape.type == SHAPE_BOX && shape.axis_y.y > LEVEL &&
	       std::fabs(above + shape.half.y) <= FLUSH;
}
} // namespace

void Colliders::gather(const Lattice &lattice, const Floor &floor, float seconds) {
	near.clear();
	soft_near.clear();
	painted.clear();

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

		if (centre.x - reach.x > high.x || centre.x + reach.x < low.x ||
		    centre.z - reach.z > high.z || centre.z + reach.z < low.z)
			continue;

		if (paints_floor(shape, centre.y + radius - floor_y)) {
			painted.push_back({&shape, centre});

			continue;
		}

		if (shape.soft.any()) {
			if (centre.y - reach.y <= high.y && centre.y + reach.y >= low.y)
				soft_near.push_back({&shape, centre});

			continue;
		}

		if (centre.y + shape.reach.y + radius <= floor_y + MIN_LENGTH ||
		    centre.y - reach.y > high.y || centre.y + reach.y < low.y)
			continue;

		near.push_back({&shape, centre});
	}
}

const Grip &Colliders::ground_under(Vec3 position, const Grip &otherwise) const {
	for (const std::vector<Near> *patches : {&soft_near, &painted})
		for (const Near &patch : *patches) {
			const Vec3 out = position - patch.centre;

			if (std::fabs(dot(out, patch.shape->axis_x)) <= patch.shape->half.x &&
			    std::fabs(dot(out, patch.shape->axis_z)) <= patch.shape->half.z)
				return patch.shape->grip;
		}

	return otherwise;
}

bool Colliders::collide(Vec3 &v, Vec3 position, float scale) const {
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
		held |= contact(v, normal, depth, other.shape->grip.scaled(scale));
	}

	return held;
}
