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