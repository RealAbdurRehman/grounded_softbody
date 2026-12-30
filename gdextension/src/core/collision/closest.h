#pragma once

#include "core/common/vec3.h"
#include "core/elements/triangle.h"

#include <algorithm>

// Closest spot and each corner's share
inline Vec3 weights_at(Vec3 p, Vec3 a, Vec3 b, Vec3 c, bool &on_face) {
	on_face = false;

	const Vec3 ab = b - a;
	const Vec3 ac = c - a;

	const Vec3 ap = p - a;

	const float d1 = dot(ab, ap);
	const float d2 = dot(ac, ap);
	if (d1 <= 0.0f && d2 <= 0.0f)
		return {1.0f, 0.0f, 0.0f};

	const Vec3 bp = p - b;

	const float d3 = dot(ab, bp);
	const float d4 = dot(ac, bp);
	if (d3 >= 0.0f && d4 <= d3)
		return {0.0f, 1.0f, 0.0f};

	const float vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
		const float share = d1 / (d1 - d3);
		return {1.0f - share, share, 0.0f};
	}

	const Vec3 cp = p - c;

	const float d5 = dot(ab, cp);
	const float d6 = dot(ac, cp);
	if (d6 >= 0.0f && d5 <= d6)
		return {0.0f, 0.0f, 1.0f};

	const float vb = d5 * d2 - d1 * d6;

	if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
		const float share = d2 / (d2 - d6);
		return {1.0f - share, 0.0f, share};
	}

	const float va = d3 * d6 - d5 * d4;

	if (va <= 0.0f && d4 - d3 >= 0.0f && d5 - d6 >= 0.0f) {
		const float share = (d4 - d3) / (d4 - d3 + d5 - d6);
		return {0.0f, 1.0f - share, share};
	}

	on_face = true;

	const float scale = 1.0f / (va + vb + vc);

	const float v = vb * scale;
	const float w = vc * scale;

	return {1.0f - v - w, v, w};
}

// Triangle thickness
inline float reach_of(const Triangle &triangle, float radius) {
	return std::min(radius, 0.5f * triangle.shortest);
}