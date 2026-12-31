#pragma once

#include "core/common/vec3.h"
#include "core/elements/triangle.h"

#include <algorithm>

constexpr float PARALLEL = 0.01f;
constexpr float SEGMENT_END = 0.001f;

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

inline bool closest_inside(Vec3 a, Vec3 along_a, Vec3 b, Vec3 along_b, float &s, float &t) {
	const Vec3 offset = a - b;

	const float aa = dot(along_a, along_a);
	const float ab = dot(along_a, along_b);
	const float bb = dot(along_b, along_b);

	const float ao = dot(along_a, offset);
	const float bo = dot(along_b, offset);

	const float det = aa * bb - ab * ab;
	if (det <= PARALLEL * PARALLEL * aa * bb)
		return false;

	s = (ab * bo - ao * bb) / det;
	t = (aa * bo - ab * ao) / det;

	return s > SEGMENT_END && s < 1.0f - SEGMENT_END && t > SEGMENT_END && t < 1.0f - SEGMENT_END;
}

inline float point_to_line(Vec3 p, Vec3 start, Vec3 along) {
	const float size = dot(along, along);
	const float t = size > 0.0f ? std::clamp(dot(p - start, along) / size, 0.0f, 1.0f) : 0.0f;

	return length(p - (start + along * t));
}

// Shortest distance between two edges
inline float line_gap(Vec3 a, Vec3 along_a, Vec3 b, Vec3 along_b) {
	float s = 0.0f;
	float t = 0.0f;
	if (closest_inside(a, along_a, b, along_b, s, t))
		return length(a + along_a * s - (b + along_b * t));

	return std::min({point_to_line(a, b, along_b), point_to_line(a + along_a, b, along_b),
	                 point_to_line(b, a, along_a), point_to_line(b + along_b, a, along_a)});
}
