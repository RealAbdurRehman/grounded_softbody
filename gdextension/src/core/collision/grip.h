#pragma once

#include <algorithm>
#include <cmath>

constexpr float MAX_SPEED_GRIP = 5.0f;

// How well ground holds a sliding node
struct Grip {
	float still = 1.2f;
	float sliding = 0.75f;

	float stribeck = 6.0f;
	float drag = 0.01f;

	float at(float speed) const {
		const float share = speed / stribeck;

		return sliding + (still - sliding) * std::exp(-share * share) +
		       std::min(drag * speed, MAX_SPEED_GRIP);
	}

	Grip scaled(float by) const {
		return {still * by, sliding * by, stribeck, drag * by};
	}
};
