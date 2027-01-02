#include "core/collision/shapes.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float FLAT = 0.0001f;
constexpr float DEEP = 0.25f;

constexpr int ROUND_SIDES = 16;

float box_distance(Vec3 p, Vec3 half, Vec3 &normal) {
	const Vec3 q = {std::fabs(p.x) - half.x, std::fabs(p.y) - half.y, std::fabs(p.z) - half.z};

	if (q.x > 0.0f || q.y > 0.0f || q.z > 0.0f) {
		const Vec3 out = {std::copysign(std::max(q.x, 0.0f), p.x),
		                  std::copysign(std::max(q.y, 0.0f), p.y),
		                  std::copysign(std::max(q.z, 0.0f), p.z)};

		const float distance = length(out);
		normal = out * (1.0f / distance);

		return distance;
	}

	if (q.x > q.y && q.x > q.z) {
		normal = {std::copysign(1.0f, p.x), 0.0f, 0.0f};
		return q.x;
	}

	if (q.y > q.z) {
		normal = {0.0f, std::copysign(1.0f, p.y), 0.0f};
		return q.y;
	}

	normal = {0.0f, 0.0f, std::copysign(1.0f, p.z)};
	return q.z;
}

float sphere_distance(Vec3 p, float radius, Vec3 &normal) {
	const float distance = length(p);
	normal = distance > MIN_LENGTH ? p * (1.0f / distance) : Vec3{0.0f, 1.0f, 0.0f};

	return distance - radius;
}

float cylinder_distance(Vec3 p, float radius, float half_height, Vec3 &normal) {
	const float radial = std::sqrt(p.x * p.x + p.z * p.z);

	const Vec3 side =
	    radial > MIN_LENGTH ? Vec3{p.x / radial, 0.0f, p.z / radial} : Vec3{1.0f, 0.0f, 0.0f};

	const Vec3 cap = {0.0f, std::copysign(1.0f, p.y), 0.0f};

	const float out_side = radial - radius;
	const float out_cap = std::fabs(p.y) - half_height;

	if (out_side > 0.0f || out_cap > 0.0f) {
		const Vec3 out = side * std::max(out_side, 0.0f) + cap * std::max(out_cap, 0.0f);
		const float distance = length(out);
		normal = out * (1.0f / distance);

		return distance;
	}

	normal = out_side > out_cap ? side : cap;
	return std::max(out_side, out_cap);
}

float height_over(const Face &face, Vec3 p) {
	return dot(face.normal, p) - face.offset;
}

float hull_distance(const Shape &shape, Vec3 p, float limit, Vec3 &normal) {
	float highest = -INFINITY;
	for (const Face &face : shape.faces) {
		const float height = height_over(face, p);
		if (height > highest) {
			highest = height;
			normal = face.normal;
		}
	}

	if (highest <= 0.0f || highest >= limit)
		return highest;

	for (const Face &face : shape.faces) {
		const float height = height_over(face, p);
		if (height <= 0.0f)
			continue;

		const Vec3 flat = p - face.normal * height;
		const bool on_face =
		    std::all_of(shape.faces.begin(), shape.faces.end(),
			            [&](const Face &other) { return height_over(other, flat) <= FLAT; });

		if (on_face) {
			normal = face.normal;
			return height;
		}
	}

	float nearest = INFINITY;
	Vec3 away;

	for (const Edge &edge : shape.edges) {
		const Vec3 along = edge.to - edge.from;
		const float share = std::clamp(dot(p - edge.from, along) / dot(along, along), 0.0f, 1.0f);

		const Vec3 offset = p - (edge.from + along * share);
		if (dot(offset, offset) < nearest) {
			nearest = dot(offset, offset);
			away = offset;
		}
	}

	const float distance = std::sqrt(nearest);
	normal = away * (1.0f / distance);

	return distance;
}

void box_features(Shape &shape) {
	const Vec3 axis[3] = {shape.axis_x, shape.axis_y, shape.axis_z};
	const float half[3] = {shape.half.x, shape.half.y, shape.half.z};

	for (int bits = 0; bits < 8; bits++) {
		Corner corner;
		Vec3 inward;

		for (int k = 0; k < 3; k++) {
			const float side = bits & (1 << k) ? 1.0f : -1.0f;
			corner.at = corner.at + axis[k] * (side * half[k]);
			inward = inward - axis[k] * (side * std::min(half[k], DEEP));
		}

		corner.inner = corner.at + inward;
		shape.corners.push_back(corner);
	}

	for (int k = 0; k < 3; k++) {
		const int u = (k + 1) % 3;
		const int v = (k + 2) % 3;

		for (int bits = 0; bits < 8; bits++) {
			if (bits & (1 << k))
				continue;

			shape.edges.push_back({shape.corners[bits].at, shape.corners[bits | (1 << k)].at,
			                       axis[u] * (bits & (1 << u) ? 1.0f : -1.0f),
			                       axis[v] * (bits & (1 << v) ? 1.0f : -1.0f)});
		}
	}
}

void cylinder_features(Shape &shape) {
	const float radius = shape.half.x;
	const float half = shape.half.y;

	const auto outward = [&](float turns) {
		const float angle = TAU * turns / ROUND_SIDES;

		return shape.axis_x * std::cos(angle) + shape.axis_z * std::sin(angle);
	};

	for (int i = 0; i < ROUND_SIDES; i++) {
		for (const float end : {-1.0f, 1.0f}) {
			const Vec3 at = outward(i) * radius + shape.axis_y * (end * half);
			const Vec3 inward =
			    outward(i) * -std::min(radius, DEEP) - shape.axis_y * (end * std::min(half, DEEP));

			shape.corners.push_back({at, at + inward});
		}
	}

	for (int i = 0; i < ROUND_SIDES; i++) {
		const int next = (i + 1) % ROUND_SIDES;
		const Vec3 facet = outward(i + 0.5f);

		for (int end = 0; end < 2; end++)
			shape.edges.push_back({shape.corners[i * 2 + end].at, shape.corners[next * 2 + end].at,
			                       shape.axis_y * (end ? 1.0f : -1.0f), facet});

		shape.edges.push_back(
		    {shape.corners[i * 2].at, shape.corners[i * 2 + 1].at, outward(i - 0.5f), facet});
	}
}

void hull_features(Shape &shape) {
	for (Edge &edge : shape.edges) {
		int found = 0;

		for (const Face &face : shape.faces) {
			if (std::fabs(height_over(face, edge.from)) >= FLAT * 10.0f ||
			    std::fabs(height_over(face, edge.to)) >= FLAT * 10.0f)
				continue;

			(found++ ? edge.right : edge.left) = face.normal;
			if (found == 2)
				break;
		}

		for (const Vec3 point : {edge.from, edge.to}) {
			const bool known =
			    std::any_of(shape.corners.begin(), shape.corners.end(), [&](const Corner &other) {
				    return length(other.at - point) < MIN_LENGTH;
			    });

			if (!known)
				shape.corners.push_back({point, point});
		}
	}

	for (Corner &corner : shape.corners) {
		Vec3 inward;

		for (const Face &face : shape.faces)
			if (std::fabs(height_over(face, corner.at)) < FLAT * 10.0f)
				inward = inward - face.normal;

		if (length(inward) < MIN_LENGTH)
			continue;

		inward = inward * (1.0f / length(inward));

		float room = DEEP * 2.0f;
		for (const Face &face : shape.faces) {
			const float rise = dot(face.normal, inward);

			if (rise > FLAT)
				room = std::min(room, -height_over(face, corner.at) / rise);
		}

		corner.inner = corner.at + inward * (room * 0.5f);
	}
}
} // namespace

void set_features(Shape &shape) {
	if (shape.type == SHAPE_HULL) {
		shape.corners.clear();
		hull_features(shape);

		return;
	}

	shape.corners.clear();
	shape.edges.clear();

	if (shape.type == SHAPE_BOX)
		box_features(shape);
	else if (shape.type == SHAPE_CYLINDER)
		cylinder_features(shape);
	else {
		shape.corners.push_back({});
		shape.round = shape.half.x;
	}
}

void set_hull(Shape &shape, const std::vector<Vec3> &points) {
	shape.type = SHAPE_HULL;
	shape.faces.clear();
	shape.edges.clear();

	const size_t count = points.size();
	for (size_t i = 0; i < count; i++) {
		for (size_t j = i + 1; j < count; j++) {
			for (size_t k = j + 1; k < count; k++) {
				Vec3 normal = cross(points[j] - points[i], points[k] - points[i]);
				if (length(normal) < MIN_LENGTH)
					continue;

				normal = normal * (1.0f / length(normal));
				Face face = {normal, dot(normal, points[i])};

				float above = 0.0f;
				float below = 0.0f;

				for (const Vec3 &p : points) {
					above = std::max(above, height_over(face, p));
					below = std::min(below, height_over(face, p));
				}

				if (above > FLAT && below < -FLAT)
					continue;

				if (above > FLAT)
					face = {normal * -1.0f, -face.offset};

				const bool known =
				    std::any_of(shape.faces.begin(), shape.faces.end(), [&](const Face &other) {
					    return dot(other.normal, face.normal) > 1.0f - FLAT &&
						       std::fabs(other.offset - face.offset) < FLAT * 10.0f;
				    });

				if (!known)
					shape.faces.push_back(face);
			}
		}
	}

	for (size_t i = 0; i < count; i++) {
		for (size_t j = i + 1; j < count; j++) {
			const Vec3 along = points[j] - points[i];
			if (length(along) < MIN_LENGTH)
				continue;

			const auto shared =
			    std::count_if(shape.faces.begin(), shape.faces.end(), [&](const Face &face) {
				    return std::fabs(height_over(face, points[i])) < FLAT * 10.0f &&
					       std::fabs(height_over(face, points[j])) < FLAT * 10.0f;
			    });

			if (shared >= 2)
				shape.edges.push_back({points[i], points[j]});
		}
	}

	shape.reach = {};
	for (const Vec3 &p : points) {
		shape.reach.x = std::max(shape.reach.x, std::fabs(p.x));
		shape.reach.y = std::max(shape.reach.y, std::fabs(p.y));
		shape.reach.z = std::max(shape.reach.z, std::fabs(p.z));
	}
}

void set_reach(Shape &shape) {
	const Vec3 x = shape.axis_x;
	const Vec3 y = shape.axis_y;
	const Vec3 z = shape.axis_z;

	const Vec3 half = shape.half;

	if (shape.type == SHAPE_BOX)
		shape.reach = {std::fabs(x.x) * half.x + std::fabs(y.x) * half.y + std::fabs(z.x) * half.z,
		               std::fabs(x.y) * half.x + std::fabs(y.y) * half.y + std::fabs(z.y) * half.z,
		               std::fabs(x.z) * half.x + std::fabs(y.z) * half.y + std::fabs(z.z) * half.z};
	else if (shape.type == SHAPE_SPHERE)
		shape.reach = {half.x, half.x, half.x};
	else if (shape.type == SHAPE_CYLINDER) {
		const auto side = [&](float share) {
			return std::fabs(share) * half.y +
			       std::sqrt(std::max(0.0f, 1.0f - share * share)) * half.x;
		};

		shape.reach = {side(y.x), side(y.y), side(y.z)};
	}
}

float surface_distance(const Shape &shape, Vec3 offset, float limit, Vec3 &normal) {
	if (shape.type == SHAPE_HULL)
		return hull_distance(shape, offset, limit, normal);

	const Vec3 p = {dot(offset, shape.axis_x), dot(offset, shape.axis_y),
	                dot(offset, shape.axis_z)};

	Vec3 own;
	float distance = 0.0f;

	if (shape.type == SHAPE_BOX)
		distance = box_distance(p, shape.half, own);
	else if (shape.type == SHAPE_SPHERE)
		distance = sphere_distance(p, shape.half.x, own);
	else
		distance = cylinder_distance(p, shape.half.x, shape.half.y, own);

	normal = shape.axis_x * own.x + shape.axis_y * own.y + shape.axis_z * own.z;

	return distance;
}
