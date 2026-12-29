#pragma once

#include "core/common/vec3.h"

#include <stdint.h>
#include <vector>

enum ShapteType : uint8_t { SHAPE_BOX, SHAPE_SPHERE, SHAPE_CYLINDER, SHAPE_HULL };

struct Face {
	Vec3 normal;
	float offset;
};

struct Edge {
	Vec3 from;
	Vec3 to;
};

struct Shape {
	ShapteType type = SHAPE_BOX;
	double centre[3] = {0.0, 0.0, 0.0};

	Vec3 axis_x = {1.0f, 0.0f, 0.0f};
	Vec3 axis_y = {0.0f, 1.0f, 0.0f};
	Vec3 axis_z = {0.0f, 0.0f, 1.0f};

	Vec3 half;
	Vec3 reach;

	std::vector<Face> faces;
	std::vector<Edge> edges;
};

void set_hull(Shape &shape, const std::vector<Vec3> &points);
void set_reach(Shape &shape);

float surface_distance(const Shape &shape, Vec3 offset, float limit, Vec3 &normal);