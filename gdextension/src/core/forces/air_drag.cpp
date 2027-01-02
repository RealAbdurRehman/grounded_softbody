#include "core/forces/air_drag.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float AIR_DENSITY = 1.225f;

constexpr int HOLD_STEPS = 10; // Steps each push is reused

constexpr float NODE_TRIANGLES = 8.0f; // Triangles that can share a node
} // namespace

void AirDrag::measure(const Lattice &lattice) {
	const float press = AIR_DENSITY * coefficient / 8.0f;
	const float hold = DT * HOLD_STEPS;

	pushes.assign(lattice.position.size(), {});

	for (const Triangle &triangle : lattice.triangles) {
		if (is_torn(triangle, lattice.beams))
			continue;

		const int32_t a = triangle.a;
		const int32_t b = triangle.b;
		const int32_t c = triangle.c;

		const Vec3 face = cross(lattice.position[b] - lattice.position[a],
		                        lattice.position[c] - lattice.position[a]);
		const float size = length(face);
		if (size <= 0.0f)
			continue;

		const Vec3 v =
		    (lattice.velocity[a] + lattice.velocity[b] + lattice.velocity[c]) * (1.0f / 3.0f);

		const float drag = press * length(v);

		const float give = std::max({lattice.give(a), lattice.give(b), lattice.give(c)});

		// Stops very light nodes being thrown back
		const float over = drag * size * give * hold * NODE_TRIANGLES / 3.0f;

		const Vec3 push = face * (-drag * dot(face, v) / (3.0f * size * std::max(1.0f, over)));

		pushes[a] = pushes[a] + push;
		pushes[b] = pushes[b] + push;
		pushes[c] = pushes[c] + push;
	}
}

void AirDrag::apply(Lattice &lattice) {
	if (coefficient <= 0.0f || lattice.triangles.empty())
		return;

	if (age == 0 || pushes.size() != lattice.position.size())
		measure(lattice);

	age = (age + 1) % HOLD_STEPS;

	for (size_t i = 0; i < pushes.size(); i++)
		lattice.force[i] = lattice.force[i] + pushes[i];
}
