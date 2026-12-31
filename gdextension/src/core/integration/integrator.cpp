#include "core/integration/integrator.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
Vec3 rolling_resistance(Vec3 v, float loss) {
	const float speed = std::sqrt(v.x * v.x + v.z * v.z);
	if (speed > ROLL_SPEED)
		return v;

	const float keep = std::max(0.0f, 1.0f - loss / std::max(speed, FADE_SPEED));
	v.x *= keep;
	v.z *= keep;

	return v;
}
} // namespace

void accelerate(Lattice &lattice) {
	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		Vec3 v = lattice.velocity[i] + lattice.force[i] * (DT * lattice.inv_mass[i]);
		v.y -= GRAVITY * DT;

		lattice.velocity[i] = v;
		lattice.force[i] = {};
	}
}

void integrate(Lattice &lattice, const Colliders &colliders, Bodies &bodies) {
	const float loss = ROLLING * lattice.floor_push;

	float pushed = 0.0f;
	float mass = 0.0f;

	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		const float own = lattice.grip[i];

		Vec3 v = lattice.velocity[i];
		bodies.push(v, lattice.position[i], lattice.inv_mass[i], colliders.radius, own);

		const float falling = v.y;

		bool held = false;
		if (colliders.busy()) {
			Vec3 hit = v;
			held = colliders.collide(hit, lattice.position[i], own);

			v = hit;
		}

		if (held || (v.x == 0.0f && v.z == 0.0f))
			pushed += (v.y - falling) / lattice.inv_mass[i];

		mass += 1.0f / lattice.inv_mass[i];
		v = rolling_resistance(v, loss);

		lattice.velocity[i] = v;
		lattice.position[i] = lattice.position[i] + v * DT;
	}

	lattice.floor_push = mass > 0.0f ? pushed / mass : 0.0f;
}