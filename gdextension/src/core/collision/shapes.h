#pragma once

#include "core/collision/grip.h"
#include "core/ground/soft.h"

#include "core/common/vec3.h"

#include <stdint.h>
#include <vector>

enum ShapeType : uint8_t { SHAPE_BOX, SHAPE_SPHERE, SHAPE_CYLINDER, SHAPE_HULL };

struct Face {
	Vec3 normal;
	float offset;
};

struct Edge {
	Vec3 from;
	Vec3 to;

	Vec3 left;
	Vec3 right;
};

struct Corner {
	Vec3 at;
	Vec3 inner;
};

struct Shape {
	ShapeType type = SHAPE_BOX;
	double centre[3] = {0.0, 0.0, 0.0};

	Vec3 axis_x = {1.0f, 0.0f, 0.0f};
	Vec3 axis_y = {0.0f, 1.0f, 0.0f};
	Vec3 axis_z = {0.0f, 0.0f, 1.0f};

	Vec3 half;
	Vec3 reach;

	std::vector<Face> faces;
	std::vector<Edge> edges;
	std::vector<Corner> corners;

	float round = 0.0f;

	Grip grip;
	bool own_grip = false;

	Soft soft;
};

void set_hull(Shape &shape, const std::vector<Vec3> &points);
void set_reach(Shape &shape);
void set_features(Shape &shape); // Lists a shape's corners and edges

float surface_distance(const Shape &shape, Vec3 offset, float limit, Vec3 &normal);
