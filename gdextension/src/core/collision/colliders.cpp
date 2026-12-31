#include "core/collision/colliders.h"

#include "core/collision/contact.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float GATHER_SLACK = 0.5f;

constexpr float FLUSH = 0.02f;
constexpr float LEVEL = 0.999f;

bool level_box(const Shape &shape) {
	return shape.type == SHAPE_BOX && shape.axis_y.y > LEVEL;
}

bool lies_on(const Shape &patch, const Shape &base) {
	if (!level_box(base) || base.half.y <= patch.half.y)
		return false;

	const Vec3 out = {static_cast<float>(patch.centre[0] - base.centre[0]),
	                  static_cast<float>(patch.centre[1] - base.centre[1]),
	                  static_cast<float>(patch.centre[2] - base.centre[2])};

	return std::fabs(out.y + patch.half.y - base.half.y) <= FLUSH &&
	       std::fabs(dot(out, base.axis_x)) <= base.half.x &&
	       std::fabs(dot(out, base.axis_z)) <= base.half.z;
}

bool only_paints(const Shape &shape, const std::vector<Shape> &shapes) {
	if (!shape.own_grip || !level_box(shape))
		return false;

	return std::any_of(shapes.begin(), shapes.end(),
	                   [&](const Shape &base) { return lies_on(shape, base); });
}
} // namespace

void Colliders::gather(const Lattice &lattice, float seconds) {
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

	for (const Shape &shape : shapes) {
		const Vec3 centre = lattice.to_local(shape.centre[0], shape.centre[1], shape.centre[2]);
		const Vec3 reach = shape.reach + Vec3{slack, slack, slack};

		if (centre.x - reach.x > high.x || centre.x + reach.x < low.x ||
		    centre.z - reach.z > high.z || centre.z + reach.z < low.z)
			continue;

		if (only_paints(shape, shapes)) {
			painted.push_back({&shape, centre});

			continue;
		}

		if (shape.soft.any()) {
			if (centre.y - reach.y <= high.y && centre.y + reach.y >= low.y)
				soft_near.push_back({&shape, centre});

			continue;
		}

		if (centre.y - reach.y > high.y || centre.y + reach.y < low.y)
			continue;

		near.push_back({&shape, centre});
	}
}

const Grip &Colliders::ground_under(Vec3 position, const Grip &otherwise) const {
	for (const std::vector<Near> *patches : {&soft_near, &painted})
		for (const Near &patch : *patches) {
			const Vec3 out = position - patch.centre;
			const Shape &shape = *patch.shape;

			if (std::fabs(dot(out, shape.axis_x)) <= shape.half.x &&
			    std::fabs(dot(out, shape.axis_y)) <= shape.half.y + radius + FLUSH &&
			    std::fabs(dot(out, shape.axis_z)) <= shape.half.z)
				return shape.grip;
		}

	return otherwise;
}

float Colliders::top_under(Vec3 position) const {
	float top = -INFINITY;

	for (const Near &other : near) {
		const Shape &shape = *other.shape;
		const Vec3 out = position - other.centre;

		if (level_box(shape) && out.y > 0.0f && std::fabs(dot(out, shape.axis_x)) <= shape.half.x &&
		    std::fabs(dot(out, shape.axis_z)) <= shape.half.z)
			top = std::max(top, other.centre.y + shape.half.y);
	}

	return top;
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
		const Grip &grip =
		    normal.y > LEVEL ? ground_under(position, other.shape->grip) : other.shape->grip;
		held |= contact(v, normal, depth, grip.scaled(scale));
	}

	return held;
}
