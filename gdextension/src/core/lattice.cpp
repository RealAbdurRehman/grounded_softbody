#include "core/lattice.h"

namespace {
constexpr float RECENTRE_DISTANCE = 16.0f;
} // namespace

int Lattice::add_node(double x, double y, double z, float mass) {
	if (position.empty()) {
		origin[0] = std::round(x);
		origin[1] = std::round(y);
		origin[2] = std::round(z);
	}

	position.push_back(to_local(x, y, z));
	velocity.push_back({});

	force.push_back({});
	inv_mass.push_back(1.0f / mass);

	return static_cast<int>(position.size()) - 1;
}

int Lattice::add_beam(int a, int b, float spring, float damp) {
	const float rest = length(position[b] - position[a]);
	beams.push_back({a, b, rest, spring, damp});
	beams.back().original = rest;

	return static_cast<int>(beams.size()) - 1;
}

Vec3 Lattice::to_local(double x, double y, double z) const {
	return {static_cast<float>(x - origin[0]), static_cast<float>(y - origin[1]),
	        static_cast<float>(z - origin[2])};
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