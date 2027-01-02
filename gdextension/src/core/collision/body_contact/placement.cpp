#include "core/collision/body_contact/placement.h"
#include "core/collision/body_contact/patches.h"

#include "core/collision/closest.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {
constexpr float STEP_OUT = 0.05f;

constexpr int MOST_STEPS = 2000;

constexpr float NUDGE = 0.001f;

struct Face {
	Vec3 a;
	Vec3 b;
	Vec3 c;

	Patches::Box box;
};

struct Hull {
	const Lattice *lattice;
	Patches::Box box;

	std::vector<Face> faces;

	int axis = 0;
	float widest = 0.0f;

	bool closed = false; // True if the skin has no holes
};

float along(Vec3 v, int axis) {
	return axis == 0 ? v.x : axis == 1 ? v.y : v.z;
}

bool closed(const Lattice &lattice) {
	std::vector<std::pair<int32_t, int32_t>> sides;

	for (const Triangle &t : lattice.triangles) {
		if (is_torn(t, lattice.beams))
			continue;

		sides.push_back(std::minmax(t.a, t.b));
		sides.push_back(std::minmax(t.b, t.c));
		sides.push_back(std::minmax(t.c, t.a));
	}

	std::sort(sides.begin(), sides.end());

	for (size_t i = 0; i < sides.size(); i++) {
		const bool before = i > 0 && sides[i - 1] == sides[i];
		const bool after = i + 1 < sides.size() && sides[i + 1] == sides[i];

		if (!before && !after)
			return false;
	}

	return true;
}

Hull hull_of(const Lattice &lattice) {
	Hull hull = {&lattice, {lattice.position[0], lattice.position[0]}};

	for (const Vec3 &p : lattice.position) {
		hull.box.low = lowest_of(hull.box.low, p);
		hull.box.high = highest_of(hull.box.high, p);
	}

	const Vec3 size = hull.box.high - hull.box.low;
	hull.axis = size.x > size.y && size.x > size.z ? 0 : size.y > size.z ? 1 : 2;

	for (const Triangle &t : lattice.triangles) {
		if (is_torn(t, lattice.beams))
			continue;

		const Vec3 a = lattice.position[t.a];
		const Vec3 b = lattice.position[t.b];
		const Vec3 c = lattice.position[t.c];

		const Patches::Box box = {lowest_of(a, lowest_of(b, c)), highest_of(a, highest_of(b, c))};

		hull.faces.push_back({a, b, c, box});
		hull.widest = std::max(hull.widest, along(box.high - box.low, hull.axis));
	}

	std::sort(hull.faces.begin(), hull.faces.end(), [&](const Face &one, const Face &two) {
		return along(one.box.low, hull.axis) < along(two.box.low, hull.axis);
	});

	hull.closed = closed(lattice);

	return hull;
}

bool pierces(Vec3 start, Vec3 line, const Face &face, float edge) {
	const Vec3 ab = face.b - face.a;
	const Vec3 ac = face.c - face.a;

	const Vec3 side = cross(line, ac);
	const float det = dot(ab, side);

	if (std::fabs(det) <= PARALLEL * length(ab) * length(side))
		return false;

	const Vec3 from = start - face.a;
	const Vec3 other = cross(from, ab);

	const float u = dot(from, side) / det;
	const float v = dot(line, other) / det;
	const float t = dot(ac, other) / det;

	return u > edge && v > edge && u + v < 1.0f - edge && t > edge && t < 1.0f - edge;
}

bool cuts_through(const Hull &edges, const Hull &faces, Vec3 shift) {
	const int axis = faces.axis;

	for (const Face &own : edges.faces) {
		const Vec3 corners[3] = {own.a + shift, own.b + shift, own.c + shift};

		for (int side = 0; side < 3; side++) {
			const Vec3 p = corners[side];
			const Vec3 q = corners[(side + 1) % 3];

			const Patches::Box line = {lowest_of(p, q), highest_of(p, q)};
			if (!line.overlaps(faces.box, 0.0f))
				continue;

			const float from = along(line.low, axis) - faces.widest;
			auto face = std::lower_bound(
			    faces.faces.begin(), faces.faces.end(), from,
			    [&](const Face &one, float at) { return along(one.box.low, axis) < at; });

			for (; face != faces.faces.end(); ++face) {
				if (along(face->box.low, axis) > along(line.high, axis))
					break;

				if (face->box.overlaps(line, 0.0f) && pierces(p, q - p, *face, SEGMENT_END))
					return true;
			}
		}
	}

	return false;
}

// True if a point is inside the body
bool holds(const Hull &hull, Vec3 point) {
	const Vec3 ray = {830.0f, 490.0f, 270.0f};
	bool inside = false;

	for (const Face &face : hull.faces) {
		const Vec3 high = face.box.high;
		if (high.x < point.x || high.y < point.y || high.z < point.z)
			continue;

		if (pierces(point, ray, face, 0.0f))
			inside = !inside;
	}

	return inside;
}

bool has_inside(const Hull &outer, const Hull &inner, Vec3 shift) {
	if (!outer.closed)
		return false;

	const std::vector<Vec3> &nodes = inner.lattice->position;

	Vec3 middle;
	for (const Vec3 &p : nodes)
		middle = middle + p * (1.0f / nodes.size());

	for (const Vec3 &p : nodes) {
		const Vec3 inward = middle - p;
		const float far = length(inward);

		const Vec3 at = p + shift + (far > NUDGE ? inward * (NUDGE / far) : Vec3{});

		if (outer.box.overlaps({at, at}, 0.0f) && holds(outer, at))
			return true;
	}

	return false;
}

Vec3 between(const Lattice &from, const Lattice &to) {
	return {static_cast<float>(from.origin[0] - to.origin[0]),
	        static_cast<float>(from.origin[1] - to.origin[1]),
	        static_cast<float>(from.origin[2] - to.origin[2])};
}

bool overlapping(const Hull &one, const Hull &two, Vec3 shift) {
	const Patches::Box moved = {one.box.low + shift, one.box.high + shift};
	if (!moved.overlaps(two.box, 0.0f))
		return false;

	const Vec3 back = shift * -1.0f;

	return has_inside(two, one, shift) || has_inside(one, two, back) ||
	       cuts_through(one, two, shift) || cuts_through(two, one, back);
}
} // namespace

void move_clear(Lattice &body, const std::vector<const Lattice *> &others, float gap) {
	if (body.triangles.empty())
		return;

	const Hull mine = hull_of(body);

	std::vector<Hull> theirs;
	for (const Lattice *other : others)
		if (!other->triangles.empty())
			theirs.push_back(hull_of(*other));

	const auto clear = [&](Vec3 move) {
		return std::none_of(theirs.begin(), theirs.end(), [&](const Hull &other) {
			return overlapping(mine, other, between(body, *other.lattice) + move);
		});
	};

	if (clear({}))
		return;

	const Vec3 ways[4] = {{1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}};

	for (int step = 1; step <= MOST_STEPS; step++) {
		const float far = step * STEP_OUT;

		for (const Vec3 &way : ways)
			if (clear(way * far)) {
				body.origin[0] += way.x * (far + gap);
				body.origin[2] += way.z * (far + gap);

				return;
			}
	}
}
