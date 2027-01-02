#include "core/interaction/grab.h"

#include "core/collision/bodies.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float GRAB_RATE = 18.85f; // Pull speed
constexpr float GRAB_MAX_G = 45.0f; // Max pull
constexpr float CARRY_MAX_G = 4.0f;

constexpr float SWING_DAMP = 1.0f;
constexpr float ARM_SETTLE = 1.0f;
} // namespace

void Grab::hold(Lattice &lattice, int index, double x, double y, double z, bool rip) {
	if (lattice.fixed[index]) {
		release();

		return;
	}

	if (rip) {
		if (index != node) {
			float mass = 0.0f;
			for (float inv : lattice.inv_mass)
				mass += 1.0f / inv;

			const float own = 1.0f / lattice.inv_mass[index];
			spring = std::min(mass * GRAB_RATE * GRAB_RATE, 0.1f * own / (DT * DT));
			damp = 2.0f * mass * GRAB_RATE;
			limit = mass * GRAVITY * GRAB_MAX_G;
		}
	} else if (index != node) {
		lattice.find_pieces();

		const Piece &own = lattice.pieces[lattice.piece_of[index]];

		const auto first = lattice.piece_nodes.begin() + own.first;
		piece.assign(first, first + own.size);

		spring = own.mass * GRAB_RATE * GRAB_RATE;
		damp = 2.0f * own.mass * GRAB_RATE;
		limit = own.mass * GRAVITY * CARRY_MAX_G;

		arm = lattice.position[index] - lattice.solid_of(piece.data(), own.size).centre;
	}

	node = index;

	target[0] = x;
	target[1] = y;
	target[2] = z;
}

void Grab::release() {
	node = -1;
	piece.clear();
}

void Grab::apply(Lattice &lattice, const Colliders &colliders) {
	if (node < 0)
		return;

	Vec3 goal = lattice.to_local(target[0], target[1], target[2]);
	goal.y = std::max(goal.y, colliders.top_under(lattice.position[node]) + colliders.radius);

	if (!piece.empty()) {
		carry(lattice, goal);

		return;
	}

	Vec3 pull = (goal - lattice.position[node]) * spring;

	const float size = length(pull);
	if (size > limit)
		pull = pull * (limit / size);

	const float per_force = DT * lattice.inv_mass[node]; // Stops jitter

	const Vec3 total = lattice.force[node] + pull;
	const Vec3 next = lattice.velocity[node] + total * per_force;

	lattice.force[node] = total - next * (damp / (1.0f + damp * per_force));
}

void Grab::carry(Lattice &lattice, Vec3 goal) {
	const Solid solid = lattice.solid_of(piece.data(), static_cast<int>(piece.size()));

	Body whole;
	whole.inv_mass = 1.0f / solid.mass;
	whole.inertia = {solid.turn_x, solid.turn_y, solid.turn_z};

	const Vec3 spin = solid.spin;

	const float reach = length(arm);

	arm = arm + cross(spin, arm) * DT;
	if (reach > MIN_LENGTH)
		arm = arm * (reach / length(arm));

	arm = arm + (lattice.position[node] - solid.centre - arm) * (ARM_SETTLE * DT);

	const Vec3 speed = solid.drift + cross(spin, arm);
	const Vec3 fall = {0.0f, -GRAVITY * DT, 0.0f};
	const Vec3 wanted = (goal - solid.centre - arm) * spring - (speed + fall) * damp;

	const float drag = damp * DT; // Stops jitter
	const Vec3 x = Vec3{1.0f, 0.0f, 0.0f} + whole.give(arm, {1.0f, 0.0f, 0.0f}) * drag;
	const Vec3 y = Vec3{0.0f, 1.0f, 0.0f} + whole.give(arm, {0.0f, 1.0f, 0.0f}) * drag;
	const Vec3 z = Vec3{0.0f, 0.0f, 1.0f} + whole.give(arm, {0.0f, 0.0f, 1.0f}) * drag;

	Vec3 pull = Vec3{dot(wanted, cross(y, z)), dot(x, cross(wanted, z)), dot(x, cross(y, wanted))} *
	            (1.0f / dot(x, cross(y, z)));

	const float size = length(pull);
	if (size > limit)
		pull = pull * (limit / size);

	const Vec3 push = pull * whole.inv_mass;
	const Vec3 turn = whole.turn(cross(arm, pull)) - spin * SWING_DAMP;

	for (const int32_t i : piece) {
		const Vec3 out = lattice.position[i] - solid.centre;
		const Vec3 given = push + cross(turn, out);

		lattice.force[i] = lattice.force[i] + given * (1.0f / lattice.inv_mass[i]);
	}
}
