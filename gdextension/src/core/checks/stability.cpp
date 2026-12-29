#include "core/checks/stability.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float MAX_SPEED = 1000.0f; // Faster means a blowup
} // namespace

float beam_stability(const Lattice &lattice) {
	const size_t count = lattice.position.size();

	std::vector<float> spring(count, 0.0f);
	std::vector<float> damp(count, 0.0f);

	for (const Beam &beam : lattice.beams) {
		if (beam.broken)
			continue;

		spring[beam.a] += beam.spring;
		spring[beam.b] += beam.spring;

		damp[beam.a] += fast_damp(beam);
		damp[beam.b] += fast_damp(beam);
	}

	float worst = 0.0f;
	for (size_t i = 0; i < count; i++) {
		const float load = (spring[i] * DT * DT + 2.0f * damp[i] * DT) * lattice.inv_mass[i] * 0.5f;
		worst = std::max(worst, load);
	}

	return worst;
}

bool has_blown_up(const Lattice &lattice) {
	for (const Vec3 &v : lattice.velocity)
		if (!(dot(v, v) < MAX_SPEED * MAX_SPEED))
			return true;

	return false;
}