#include "core/interaction/grab.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float GRAB_RATE = 18.85f; // Pull speed
constexpr float GRAB_MAX_G = 45.0f; // Max pull
} // namespace

void Grab::hold(const Lattice &lattice, int index, double x, double y, double z) {
	if (index != node) {
		float mass = 0.0f;
		for (float inv : lattice.inv_mass)
			mass += 1.0f / inv;

		const float own = 1.0f / lattice.inv_mass[index];
		spring = std::min(mass * GRAB_RATE * GRAB_RATE, 0.1f * own / (DT * DT));
		damp = 2.0f * mass * GRAB_RATE;
		limit = mass * GRAVITY * GRAB_MAX_G;

		node = index;
	}

	target[0] = x;
	target[1] = y;
	target[2] = z;
}

void Grab::release() {
	node = -1;
}

void Grab::apply(Lattice &lattice, const Floor &floor) const {
	if (node < 0)
		return;

	const float floor_y = static_cast<float>(floor.height - lattice.origin[1]);

	Vec3 goal = lattice.to_local(target[0], target[1], target[2]);
	goal.y = std::max(goal.y, floor_y);

	Vec3 pull = (goal - lattice.position[node]) * spring;

	const float size = length(pull);
	if (size > limit)
		pull = pull * (limit / size);

	const float per_force = DT * lattice.inv_mass[node]; // Stops jitter

	const Vec3 total = lattice.force[node] + pull;
	const Vec3 next = lattice.velocity[node] + total * per_force;

	lattice.force[node] = total - next * (damp / (1.0f + damp * per_force));
}