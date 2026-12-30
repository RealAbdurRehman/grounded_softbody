#include "core/interaction/grab.h"

#include "core/collision/bodies.h"
#include "core/common/constants.h"

#include <algorithm>
#include <numeric>

namespace {
constexpr float GRAB_RATE = 18.85f; // Pull speed
constexpr float GRAB_MAX_G = 45.0f; // Max pull
constexpr float CARRY_MAX_G = 4.0f;

constexpr float SWING_DAMP = 1.0f;
constexpr float ARM_SETTLE = 1.0f;
constexpr float SMALL_SIZE = 0.02f;

struct Weight {
	float mass = 0.0f;

	Vec3 centre;
	Vec3 drift;
};

Weight weigh(const Lattice &lattice, const std::vector<int32_t> &piece) {
	Weight sum;
	for (const int32_t i : piece) {
		const float own = 1.0f / lattice.inv_mass[i];

		sum.mass += own;
		sum.centre = sum.centre + lattice.position[i] * own;
		sum.drift = sum.drift + lattice.velocity[i] * own;
	}

	sum.centre = sum.centre * (1.0f / sum.mass);
	sum.drift = sum.drift * (1.0f / sum.mass);

	return sum;
}

std::vector<int32_t> joined(const Lattice &lattice, int start) {
	std::vector<int32_t> root(lattice.position.size());
	std::iota(root.begin(), root.end(), 0);

	const auto find = [&](int32_t i) {
		while (root[i] != i)
			i = root[i] = root[root[i]];

		return i;
	};

	for (const Beam &beam : lattice.beams)
		if (!beam.broken)
			root[find(beam.a)] = find(beam.b);

	std::vector<int32_t> piece;
	for (int32_t i = 0; i < static_cast<int32_t>(root.size()); i++)
		if (find(i) == find(start))
			piece.push_back(i);

	return piece;
}
} // namespace

void Grab::hold(const Lattice &lattice, int index, double x, double y, double z, bool rip) {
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
		piece = joined(lattice, index);

		const Weight weight = weigh(lattice, piece);
		spring = weight.mass * GRAB_RATE * GRAB_RATE;
		damp = 2.0f * weight.mass * GRAB_RATE;
		limit = weight.mass * GRAVITY * CARRY_MAX_G;

		arm = lattice.position[index] - weight.centre;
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

void Grab::apply(Lattice &lattice, const Floor &floor) {
	if (node < 0)
		return;

	const float floor_y = static_cast<float>(floor.height - lattice.origin[1]);

	Vec3 goal = lattice.to_local(target[0], target[1], target[2]);
	goal.y = std::max(goal.y, floor_y);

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
	const Weight weight = weigh(lattice, piece);

	const float least = weight.mass * SMALL_SIZE * SMALL_SIZE;
	Axes heft = {{least, 0.0f, 0.0f}, {0.0f, least, 0.0f}, {0.0f, 0.0f, least}};

	Vec3 swing;
	for (const int32_t i : piece) {
		const float own = 1.0f / lattice.inv_mass[i];

		const Vec3 out = lattice.position[i] - weight.centre;
		const float far = dot(out, out);

		heft.x = heft.x + (Vec3{far, 0.0f, 0.0f} - out * out.x) * own;
		heft.y = heft.y + (Vec3{0.0f, far, 0.0f} - out * out.y) * own;
		heft.z = heft.z + (Vec3{0.0f, 0.0f, far} - out * out.z) * own;

		swing = swing + cross(out, lattice.velocity[i] - weight.drift) * own;
	}

	const float flip = 1.0f / dot(heft.x, cross(heft.y, heft.z));

	Body whole;
	whole.inv_mass = 1.0f / weight.mass;
	whole.inertia = {cross(heft.y, heft.z) * flip, cross(heft.z, heft.x) * flip,
	                 cross(heft.x, heft.y) * flip};

	const Vec3 spin = whole.turn(swing);

	const float reach = length(arm);

	arm = arm + cross(spin, arm) * DT;
	if (reach > MIN_LENGTH)
		arm = arm * (reach / length(arm));

	arm = arm + (lattice.position[node] - weight.centre - arm) * (ARM_SETTLE * DT);

	const Vec3 speed = weight.drift + cross(spin, arm);
	const Vec3 fall = {0.0f, -GRAVITY * DT, 0.0f};
	const Vec3 wanted = (goal - weight.centre - arm) * spring - (speed + fall) * damp;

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
		const Vec3 out = lattice.position[i] - weight.centre;
		const Vec3 given = push + cross(turn, out);

		lattice.force[i] = lattice.force[i] + given * (1.0f / lattice.inv_mass[i]);
	}
}