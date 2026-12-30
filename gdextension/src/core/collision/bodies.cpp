#include "core/collision/bodies.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr int SUPPORT_PASSES = 2;
constexpr float PUSH_OUT_SHARE = 0.2f;

Vec3 unit(Vec3 v) {
	return v * (1.0f / length(v));
}

template <class Give>
Vec3 impulse_for(Vec3 relative, Vec3 normal, float target, float friction, const Give &give) {
	const Vec3 x = give(Vec3{1.0f, 0.0f, 0.0f});
	const Vec3 y = give(Vec3{0.0f, 1.0f, 0.0f});
	const Vec3 z = give(Vec3{0.0f, 0.0f, 1.0f});

	const Vec3 wanted = normal * target - relative;
	const Vec3 stuck =
	    Vec3{dot(wanted, cross(y, z)), dot(x, cross(wanted, z)), dot(x, cross(y, wanted))} *
	    (1.0f / dot(x, cross(y, z)));

	const float push = dot(stuck, normal);
	const Vec3 side = stuck - normal * push;
	const float drag = length(side);

	if (drag <= friction * push)
		return stuck;

	const float closing = target - dot(relative, normal);
	const Vec3 slid = normal + side * (friction / drag);
	const float gain = dot(normal, give(slid));

	if (gain > 0.0f)
		return slid * (closing / gain);

	return normal * (closing / dot(normal, give(normal)));
}

void settle(Body &body) {
	if (body.inv_mass <= 0.0f)
		return;

	for (int pass = 0; pass < SUPPORT_PASSES; pass++) {
		for (const Support &support : body.supports) {
			const Vec3 relative = body.velocity + cross(body.spin, support.arm) - support.velocity;

			if (!(dot(relative, support.normal) < 0.0f))
				continue;

			const auto give = [&](Vec3 pushed) { return body.give(support.arm, pushed); };
			const Vec3 impulse = impulse_for(relative, support.normal, 0.0f, body.friction, give);

			body.velocity = body.velocity + impulse * body.inv_mass;
			body.spin = body.spin + body.turn(cross(support.arm, impulse));
		}
	}
}

void rotate(Axes &axes, Vec3 spin) {
	const Vec3 x = unit(axes.x + cross(spin, axes.x) * DT);
	const Vec3 y = axes.y + cross(spin, axes.y) * DT;

	axes.x = x;
	axes.y = unit(y - x * dot(x, y));
	axes.z = cross(axes.x, axes.y);
}
} // namespace

Vec3 Body::turn(Vec3 v) const {
	return axes.out(inertia.out(axes.in(v)));
}

Vec3 Body::give(Vec3 arm, Vec3 pushed) const {
	return pushed * inv_mass + cross(turn(cross(arm, pushed)), arm);
}

Body *Bodies::find(int64_t key) {
	for (Body &body : list)
		if (body.key == key)
			return &body;

	return nullptr;
}

void Bodies::add_shape(Body &body, const Shape &shape) {
	const Vec3 centre = {static_cast<float>(shape.centre[0]), static_cast<float>(shape.centre[1]),
	                     static_cast<float>(shape.centre[2])};

	body.reach = std::max(body.reach, length(centre) + length(shape.reach));
	body.shapes.push_back(shape);
}

void Bodies::begin(const Lattice &lattice, float seconds) {
	tick = seconds;

	list.erase(
	    std::remove_if(list.begin(), list.end(), [](const Body &body) { return !body.fresh; }),
	    list.end());

	for (Body &body : list) {
		body.fresh = false;
		body.position = lattice.to_local(body.centre[0], body.centre[1], body.centre[2]);
	}
}

void Bodies::accelerate() {
	for (Body &body : list) {
		if (body.inv_mass > 0.0f)
			body.velocity = body.velocity + body.gravity * DT;

		settle(body);
	}
}

void Bodies::push(Vec3 &v, Vec3 position, float inv_mass, float radius, float friction) {
	for (Body &body : list) {
		const Vec3 arm = position - body.position;
		const Vec3 closing = v - body.velocity - cross(body.spin, arm);
		const Vec3 ahead = arm + closing * DT;

		const float far = body.reach + radius;
		if (dot(ahead, ahead) >= far * far)
			continue;

		const Vec3 local = body.axes.in(ahead);

		for (const Shape &shape : body.shapes) {
			const Vec3 offset = local - Vec3{static_cast<float>(shape.centre[0]),
			                                 static_cast<float>(shape.centre[1]),
			                                 static_cast<float>(shape.centre[2])};

			if (std::fabs(offset.x) >= shape.reach.x + radius ||
			    std::fabs(offset.y) >= shape.reach.y + radius ||
			    std::fabs(offset.z) >= shape.reach.z + radius)
				continue;

			Vec3 normal;
			const float distance = surface_distance(shape, offset, radius, normal);

			if (distance >= radius)
				continue;

			normal = body.axes.out(normal);

			const Vec3 relative = v - body.velocity - cross(body.spin, arm);
			const float depth = radius - distance + dot(relative, normal) * DT;
			const float target =
			    depth > 0.0f ? std::min(depth * PUSH_OUT_SHARE / tick, PUSH_OUT_SPEED) : depth / DT;

			if (!(dot(relative, normal) < target))
				continue;

			const auto give = [&](Vec3 pushed) {
				return pushed * inv_mass + body.give(arm, pushed);
			};

			const Vec3 impulse = impulse_for(relative, normal, target, friction, give);

			v = v + impulse * inv_mass;

			body.velocity = body.velocity - impulse * body.inv_mass;
			body.spin = body.spin - body.turn(cross(arm, impulse));

			body.impulse = body.impulse - impulse;
			body.twist = body.twist - cross(arm, impulse);
		}
	}
}

void Bodies::move() {
	for (Body &body : list) {
		settle(body);

		body.position = body.position + body.velocity * DT;
		rotate(body.axes, body.spin);
	}
}