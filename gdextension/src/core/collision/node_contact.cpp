#include "core/collision/node_contact.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"

#include <cmath>

namespace {
constexpr float MIN_AREA = MIN_LENGTH * MIN_LENGTH;
} // namespace

bool push_node(Lattice &nodes, Lattice &faces, Vec3 shift, NodePair &pair, float radius,
               float moving, int32_t tick) {
	const Triangle &triangle = faces.triangles[pair.triangle];
	pair.wake = INFINITY;

	if (is_torn(triangle, faces.beams))
		return false;

	const Vec3 p = nodes.position[pair.node] + shift;

	const Vec3 a = faces.position[triangle.a];
	const Vec3 b = faces.position[triangle.b];
	const Vec3 c = faces.position[triangle.c];

	const float reach = reach_of(triangle, radius);

	Vec3 face = cross(b - a, c - a);
	const float area = length(face);
	face = area > MIN_AREA ? face * (1.0f / area) : Vec3{};

	const float flat = std::fabs(dot(p - a, face));
	if (flat > reach + moving) {
		pair.wake = flat - reach;
		pair.seen = 0;

		return false;
	}

	bool on_face = false;
	const Vec3 w = weights_at(p, a, b, c, on_face);

	const Vec3 offset = p - (a * w.x + b * w.y + c * w.z);
	const float apart = length(offset);
	pair.wake = apart - reach;

	Vec3 &node_v = nodes.velocity[pair.node];

	Vec3 &a_v = faces.velocity[triangle.a];
	Vec3 &b_v = faces.velocity[triangle.b];
	Vec3 &c_v = faces.velocity[triangle.c];

	const Vec3 relative = node_v - (a_v * w.x + b_v * w.y + c_v * w.z);

	if (apart >= reach + length(relative) * DT) {
		pair.seen = 0;

		return false;
	}

	const float height = dot(offset, face);
	const bool remembered =
	    pair.side != 0.0f && pair.seen >= tick - 1 && height * pair.side > -reach;

	if (!on_face || !remembered) {
		if (height != 0.0f)
			pair.side = height > 0.0f ? 1.0f : -1.0f;
		else
			pair.side = dot(relative, face) > 0.0f ? -1.0f : 1.0f;
	}

	pair.seen = tick;

	Vec3 normal = face * pair.side;
	float distance = height * pair.side;

	if (!on_face || area <= MIN_AREA) {
		if (apart < MIN_LENGTH)
			return false;

		normal = offset * (1.0f / apart);
		distance = apart;
	}

	float depth = reach - distance;
	if (depth > 0.0f)
		depth *= BODY_RECOVER;

	if (!(dot(relative, normal) < std::min(depth / DT, BODY_PUSH_SPEED)))
		return false;

	const float node_m = nodes.give(pair.node);

	const bool wall = faces.fixed[triangle.a] && faces.fixed[triangle.b] && faces.fixed[triangle.c];

	const float a_m = wall ? 0.0f : faces.inv_mass[triangle.a];
	const float b_m = wall ? 0.0f : faces.inv_mass[triangle.b];
	const float c_m = wall ? 0.0f : faces.inv_mass[triangle.c];

	const float give = node_m + w.x * w.x * a_m + w.y * w.y * b_m + w.z * w.z * c_m;
	if (give <= 0.0f)
		return false;

	Vec3 after = relative;
	contact(after, normal, depth, Grip{}.scaled(nodes.grip[pair.node]), BODY_PUSH_SPEED);

	const Vec3 impulse = (after - relative) * (1.0f / give);

	node_v = node_v + impulse * node_m;

	a_v = a_v - impulse * (w.x * a_m);
	b_v = b_v - impulse * (w.y * b_m);
	c_v = c_v - impulse * (w.z * c_m);

	return true;
}