#pragma once

#include "core/common/vec3.h"

#include <cmath>

struct Sunk {
	Vec3 area;
	Vec3 pressure;
};

inline float total(Vec3 v) {
	return v.x + v.y + v.z;
}

// How much of a triangle is under
inline Sunk sunk_part(const float (&depth)[3]) {
	struct Point {
		Vec3 at;
		float depth;
	};

	const Point corners[3] = {{{1.0f, 0.0f, 0.0f}, depth[0]},
	                          {{0.0f, 1.0f, 0.0f}, depth[1]},
	                          {{0.0f, 0.0f, 1.0f}, depth[2]}};

	Point under[4];
	int count = 0;

	for (int i = 0; i < 3; i++) {
		const Point &a = corners[i];
		const Point &b = corners[(i + 1) % 3];

		if (a.depth > 0.0f)
			under[count++] = a;

		if ((a.depth > 0.0f) != (b.depth > 0.0f))
			under[count++] = {a.at + (b.at - a.at) * (a.depth / (a.depth - b.depth)), 0.0f};
	}

	Sunk sunk;
	for (int i = 1; i + 1 < count; i++) {
		const Point &a = under[0];
		const Point &b = under[i];
		const Point &c = under[i + 1];

		const float part = std::fabs(dot(a.at, cross(b.at, c.at)));
		const float sum = a.depth + b.depth + c.depth;

		const Vec3 weighted =
		    a.at * (a.depth + sum) + b.at * (b.depth + sum) + c.at * (c.depth + sum);

		sunk.area = sunk.area + (a.at + b.at + c.at) * (part / 3.0f);
		sunk.pressure = sunk.pressure + weighted * (part / 12.0f);
	}

	return sunk;
}
