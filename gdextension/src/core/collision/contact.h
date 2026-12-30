#pragma once

#include "core/common/constants.h"
#include "core/common/vec3.h"

#include <algorithm>

// Stops motion into a surface and adds friction
inline bool contact(Vec3 &v, Vec3 normal, float depth, float friction,
                    float push = PUSH_OUT_SPEED) {
	const float lowest = std::min(depth / DT, push);
	const float into = dot(v, normal);
	if (!(into < lowest))
		return false;

	const Vec3 along = v - normal * into;
	const float slide = length(along);

	const float grip = friction * (lowest - into);
	const float keep = slide > grip ? 1.0f - grip / slide : 0.0f;

	v = along * keep + normal * lowest;

	return keep == 0.0f;
}

template <class Give>
// Push and grip when two things touch
inline Vec3 impulse_for(Vec3 relative, Vec3 normal, float target, float friction,
                        const Give &give) {
	const Vec3 x = give(Vec3{1.0f, 0.0f, 0.0f});
	const Vec3 y = give(Vec3{0.0f, 1.0f, 0.0f});
	const Vec3 z = give(Vec3{0.0f, 0.0f, 1.0f});

	const Vec3 wanted = normal * target - relative;
	const Vec3 stuck =
	    Vec3{dot(wanted, cross(y, z)), dot(x, cross(wanted, z)), dot(x, cross(y, wanted))} *
	    (1.0f / dot(x, cross(y, z)));

	const float push = dot(stuck, normal);
	const Vec3 side = stuck - normal * push;
	const float drag = length(side);

	if (drag <= friction * push)
		return stuck;

	const float closing = target - dot(relative, normal);
	const Vec3 slid = normal + side * (friction / drag);

	const float gain = dot(normal, give(slid));
	if (gain > 0.0f)
		return slid * (closing / gain);

	return normal * (closing / dot(normal, give(normal)));
}
