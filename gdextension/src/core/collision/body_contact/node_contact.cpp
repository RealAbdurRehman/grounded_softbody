#include "core/collision/body_contact/node_contact.h"
#include "core/collision/body_contact/sides.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"

#include <cmath>

namespace {
constexpr float MIN_AREA = MIN_LENGTH * MIN_LENGTH;
} // namespace

void find_node_pairs(const PatchSide &nodes, const PatchSide &faces, const Search &search,
                     const std::vector<NodePair> &before, const std::vector<NodePair> &kept,
                     std::vector<NodePair> &found) {
	const auto remember = [&](NodePair &fresh, const std::vector<NodePair> &from) {
		for (const NodePair &was : from)
			if (was.node == fresh.node && was.triangle == fresh.triangle &&
			    was.seen >= search.tick - 1) {
				fresh.seen = was.seen;
				fresh.side = was.side;
			}
	};

	const Vec3 across = nodes.at - faces.at;
	const Patches::Patch &some = nodes.patch;

	for (int32_t f = faces.patch.faces.first; f < faces.patch.faces.last; f++) {
		const int32_t id = faces.body.faces[f];
		const Triangle &triangle = faces.lattice.triangles[id];

		if (is_torn(triangle, faces.lattice.beams))
			continue;

		const Vec3 p0 = faces.lattice.position[triangle.a];
		const Vec3 p1 = faces.lattice.position[triangle.b];
		const Vec3 p2 = faces.lattice.position[triangle.c];

		const float reach = reach_of(triangle, search.radius);
		const float gap = reach + search.margin;
		const Vec3 wide = {gap, gap, gap};

		const Vec3 start = lowest_of(p0, lowest_of(p1, p2)) - wide;
		const Vec3 end = highest_of(p0, highest_of(p1, p2)) + wide;

		if (!some.now.overlaps({start + faces.at, end + faces.at}, 0.0f))
			continue;

		Vec3 face;
		bool faced = false;

		for (int32_t k = some.tested.first; k < some.tested.last; k++) {
			const int32_t node = nodes.body.tested[k];

			if (search.own && (node == triangle.a || node == triangle.b || node == triangle.c))
				continue;

			const Vec3 p = nodes.lattice.position[node] + across;
			if (p.x < start.x || p.y < start.y || p.z < start.z || p.x > end.x || p.y > end.y ||
			    p.z > end.z)
				continue;

			if (!faced) {
				face = cross(p1 - p0, p2 - p0);

				const float area = length(face);
				face = area > MIN_AREA ? face * (1.0f / area) : Vec3{};
				faced = true;
			}

			if (std::fabs(dot(p - p0, face)) >= gap)
				continue;

			bool on_face = false;
			const Vec3 w = weights_at(p, p0, p1, p2, on_face);

			const float distance = length(p - (p0 * w.x + p1 * w.y + p2 * w.z));
			if (distance >= gap)
				continue;

			NodePair fresh = {node, id, search.travel + (distance - reach), 0, 0.0f};

			remember(fresh, before);
			remember(fresh, kept);

			found.push_back(fresh);
		}
	}
}

bool push_node(Lattice &nodes, Lattice &faces, Vec3 shift, NodePair &pair, Vec3 &given,
               float radius, float moving, int32_t tick) {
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

	const bool pushed = dot(given, given) > 0.0f;

	if (!pushed && apart >= reach + length(relative) * DT) {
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

	if (on_face && !remembered && &nodes != &faces)
		pair.side = node_side(nodes, pair.node, shift, a, face, pair.side);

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

	if (!pushed && !(dot(relative, normal) < std::min(depth / DT, BODY_PUSH_SPEED)))
		return false;

	const float node_m = nodes.give(pair.node);

	const bool wall = faces.fixed[triangle.a] && faces.fixed[triangle.b] && faces.fixed[triangle.c];

	const float a_m = wall ? 0.0f : faces.inv_mass[triangle.a];
	const float b_m = wall ? 0.0f : faces.inv_mass[triangle.b];
	const float c_m = wall ? 0.0f : faces.inv_mass[triangle.c];

	const float give = node_m + w.x * w.x * a_m + w.y * w.y * b_m + w.z * w.z * c_m;
	if (give <= 0.0f)
		return false;

	const Vec3 without = relative - given * give;

	Vec3 after = without;
	contact(after, normal, depth, Grip{}.scaled(nodes.grip[pair.node]), BODY_KEPT_SPEED);

	const Vec3 total = (after - without) * (1.0f / give);
	const Vec3 impulse = total - given;

	given = total;

	node_v = node_v + impulse * node_m;

	a_v = a_v - impulse * (w.x * a_m);
	b_v = b_v - impulse * (w.y * b_m);
	c_v = c_v - impulse * (w.z * c_m);

	const float extra = std::min(depth / DT, BODY_PUSH_SPEED) - std::max(dot(after, normal), 0.0f);

	if (extra > 0.0f) {
		const Vec3 move = normal * (extra * DT / give);

		nodes.position[pair.node] = nodes.position[pair.node] + move * node_m;

		faces.position[triangle.a] = faces.position[triangle.a] - move * (w.x * a_m);
		faces.position[triangle.b] = faces.position[triangle.b] - move * (w.y * b_m);
		faces.position[triangle.c] = faces.position[triangle.c] - move * (w.z * c_m);
	}

	return true;
}
