#pragma once

#include "core/collision/contact.h"
#include "core/common/constants.h"
#include "core/common/vec3.h"

#include <algorithm>

struct Floor {
	float height = 0.0f;
	float friction = 1.0f;
	float rolling = 0.05f; // Rolling resistance
};

inline Vec3 floor_contact(Vec3 v, float depth, float friction) {
	if (v.y < std::min(depth / DT, PUSH_OUT_SPEED))
		contact(v, {0.0f, 1.0f, 0.0f}, depth, friction);

	return v;
}

inline Vec3 rolling_resistance(Vec3 v, float loss) {
	const float speed = std::sqrt(v.x * v.x + v.z * v.z);
	if (speed > ROLL_SPEED)
		return v;

	const float keep = std::max(0.0f, 1.0f - loss / std::max(speed, FADE_SPEED));
	v.x *= keep;
	v.z *= keep;

	return v;
}
