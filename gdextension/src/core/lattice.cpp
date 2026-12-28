#include "lattice.h"

#include <algorithm>

namespace {
constexpr float DT = static_cast<float>(Lattice::STEP);
constexpr float GRAVITY = 9.81f;

constexpr float MIN_LENGTH = 0.0001f; // Shorter beams are skipped
constexpr float PUSH_OUT_SPEED = 1.0f;
constexpr float MAX_SPEED = 1000.0f; // Faster means a blowup

constexpr float RECENTRE_DISTANCE = 16.0f;
constexpr int MAX_STEPS = 400;
} // namespace

int Lattice::add_node(double x, double y, double z, float mass) {
	if (position.empty()) {
		origin[0] = std::round(x);
		origin[1] = std::round(y);
		origin[2] = std::round(z);
	}

	position.push_back({static_cast<float>(x - origin[0]), static_cast<float>(y - origin[1]),
	                    static_cast<float>(z - origin[2])});
	velocity.push_back({});

	force.push_back({});
	inv_mass.push_back(1.0f / mass);

	return static_cast<int>(position.size()) - 1;
}

int Lattice::add_beam(int a, int b, float spring, float damp) {
	const float rest = length(position[b] - position[a]);
	beams.push_back({a, b, rest, spring, damp});

	return static_cast<int>(beams.size()) - 1;
}

int Lattice::advance(double delta) {
	if (exploded || delta <= 0.0)
		return 0;

	pending += delta;

	int steps = static_cast<int>(pending / STEP + 1e-6);
	pending -= steps * STEP;

	steps = std::min(steps, MAX_STEPS);
	for (int i = 0; i < steps; i++)
		step();

	check_speeds();
	recentre();

	return steps;
}

void Lattice::step() {
	for (Beam &beam : beams) {
		const Vec3 axis = position[beam.b] - position[beam.a];
		const float current = length(axis);

		if (current < MIN_LENGTH)
			continue;

		const Vec3 normal = axis * (1.0f / current);
		const float rate = dot(velocity[beam.b] - velocity[beam.a], normal);

		const float tension = beam.spring * (current - beam.rest) + beam.damp * rate;
		if (std::fabs(tension) > std::fabs(beam.peak))
			beam.peak = tension;

		const Vec3 pull = normal * tension;
		force[beam.a] = force[beam.a] + pull;
		force[beam.b] = force[beam.b] - pull;
	}

	const float floor_y = static_cast<float>(floor_height - origin[1]);

	const size_t count = position.size();
	for (size_t i = 0; i < count; i++) {
		Vec3 v = velocity[i] + force[i] * (DT * inv_mass[i]);
		v.y -= GRAVITY * DT;

		const float lowest = std::min((floor_y - position[i].y) / DT, PUSH_OUT_SPEED);
		if (v.y < lowest) {
			const float grip = friction * (lowest - v.y);
			const float slide = std::sqrt(v.x * v.x + v.z * v.z);
			const float keep = slide > grip ? 1.0f - grip / slide : 0.0f;

			v.x *= keep;
			v.y = lowest;
			v.z *= keep;
		}

		velocity[i] = v;
		position[i] = position[i] + v * DT;
		force[i] = {};
	}
}

float Lattice::stability() const {
	std::vector<float> spring(position.size(), 0.0f);
	std::vector<float> damp(position.size(), 0.0f);

	for (const Beam &beam : beams) {
		spring[beam.a] += beam.spring;
		spring[beam.b] += beam.spring;

		damp[beam.a] += beam.damp;
		damp[beam.b] += beam.damp;
	}

	float worst = 0.0f;
	for (size_t i = 0; i < position.size(); i++) {
		const float load = (spring[i] * DT * DT + 2.0f * damp[i] * DT) * inv_mass[i] * 0.5f;
		worst = std::max(worst, load);
	}

	return worst;
}

void Lattice::check_speeds() {
	for (const Vec3 &v : velocity)
		if (!(dot(v, v) < MAX_SPEED * MAX_SPEED))
			exploded = true;
}

void Lattice::recentre() {
	if (position.empty())
		return;

	const Vec3 first = position[0];
	if (std::fabs(first.x) < RECENTRE_DISTANCE && std::fabs(first.y) < RECENTRE_DISTANCE &&
	    std::fabs(first.z) < RECENTRE_DISTANCE)
		return;

	const Vec3 shift = {std::round(first.x), std::round(first.y), std::round(first.z)};
	origin[0] += shift.x;
	origin[1] += shift.y;
	origin[2] += shift.z;

	for (Vec3 &p : position)
		p = p - shift;
}