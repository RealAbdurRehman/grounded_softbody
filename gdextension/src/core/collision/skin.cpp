#include "core/collision/skin.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"
#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float SLACK = 0.05f;

constexpr float CONE = 0.01f;
constexpr float END = 0.001f;

constexpr float SAME_DEPTH = 0.01f;
constexpr float DEEPEST = 0.25f;

constexpr int MAX_DEEP = 8;

Vec3 lowest(Vec3 a, Vec3 b) {
	return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

Vec3 highest(Vec3 a, Vec3 b) {
	return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

bool apart(Vec3 low, Vec3 high, Vec3 other_low, Vec3 other_high, float gap) {
	return low.x - gap > other_high.x || high.x + gap < other_low.x || low.y - gap > other_high.y ||
	       high.y + gap < other_low.y || low.z - gap > other_high.z || high.z + gap < other_low.z;
}

bool rim_near(const Shape &shape, const Axes &turn, Vec3 centre, Vec3 low, Vec3 high) {
	const float gap = shape.round + DEEPEST;

	const auto near = [&](Vec3 from, Vec3 to) {
		const Vec3 a = centre + turn.out(from);
		const Vec3 b = centre + turn.out(to);

		return !apart(lowest(a, b), highest(a, b), low, high, gap);
	};

	return std::any_of(shape.corners.begin(), shape.corners.end(),
	                   [&](const Corner &corner) { return near(corner.at, corner.inner); }) ||
	       std::any_of(shape.edges.begin(), shape.edges.end(),
	                   [&](const Edge &edge) { return near(edge.from, edge.to); });
}

Vec3 spread(const Axes &turn, Vec3 reach) {
	const auto size = [](Vec3 v) { return Vec3{std::fabs(v.x), std::fabs(v.y), std::fabs(v.z)}; };

	return size(turn.x) * reach.x + size(turn.y) * reach.y + size(turn.z) * reach.z;
}

bool crosses(Vec3 from, Vec3 to, Vec3 a, Vec3 b, Vec3 c, float &share) {
	const Vec3 along = to - from;

	const Vec3 ab = b - a;
	const Vec3 ac = c - a;

	const Vec3 p = cross(along, ac);

	const float det = dot(ab, p);
	if (std::fabs(det) < 1e-10f)
		return false;

	const float scale = 1.0f / det;
	const Vec3 offset = from - a;

	const float u = dot(offset, p) * scale;
	if (u < -END || u > 1.0f + END)
		return false;

	const Vec3 q = cross(offset, ab);

	const float v = dot(along, q) * scale;
	if (v < -END || u + v > 1.0f + END)
		return false;

	share = dot(ac, q) * scale;

	return share >= 0.0f && share <= 1.0f;
}
} // namespace

void Skin::add(const Lattice &lattice, const Shape &shape, Body *body, Vec3 centre) {
	if (count == near.size())
		near.push_back({});

	Near &other = near[count];
	other.shape = &shape;
	other.body = body;
	other.centre = centre;

	other.triangles.clear();
	other.sides.clear();

	Vec3 middle = centre;
	Axes turn;

	place(other, middle, turn);

	const Vec3 reach = spread(turn, shape.reach);
	const float moving = body ? length(body->velocity) + length(body->spin) * body->reach : 0.0f;

	Vec3 low = {INFINITY, INFINITY, INFINITY};
	Vec3 high = low * -1.0f;

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		const Triangle &triangle = lattice.triangles[i];

		if (!body && lattice.through_ground[triangle.a] && lattice.through_ground[triangle.b] &&
		    lattice.through_ground[triangle.c])
			continue;

		const Vec3 a = lattice.position[triangle.a];
		const Vec3 b = lattice.position[triangle.b];
		const Vec3 c = lattice.position[triangle.c];

		const float fastest =
		    std::max({length(lattice.velocity[triangle.a]), length(lattice.velocity[triangle.b]),
			          length(lattice.velocity[triangle.c])});
		const float margin = radius + SLACK + (fastest + moving) * tick;

		if (apart(lowest(a, lowest(b, c)), highest(a, highest(b, c)), middle - reach,
		          middle + reach, margin) ||
		    is_torn(triangle, lattice.beams))
			continue;

		other.triangles.push_back(static_cast<int32_t>(i));

		const Vec3 grow = {margin, margin, margin};
		low = lowest(low, lowest(a, lowest(b, c)) - grow);
		high = highest(high, highest(a, highest(b, c)) + grow);

		const int32_t ends[3][2] = {
		    {triangle.a, triangle.b}, {triangle.b, triangle.c}, {triangle.c, triangle.a}};

		for (int side = 0; side < 3; side++) {
			if (!body && lattice.through_ground[ends[side][0]] &&
			    lattice.through_ground[ends[side][1]])
				continue;

			other.sides.push_back({std::min(ends[side][0], ends[side][1]),
			                       std::max(ends[side][0], ends[side][1]), triangle.edges[side],
			                       triangle.shortest});
		}
	}

	if (other.triangles.empty() || !rim_near(shape, turn, middle, low, high))
		return;

	const auto before = [](const Side &x, const Side &y) {
		return x.a != y.a ? x.a < y.a : x.b != y.b ? x.b < y.b : x.shortest < y.shortest;
	};

	const auto same = [](const Side &x, const Side &y) { return x.a == y.a && x.b == y.b; };

	std::sort(other.sides.begin(), other.sides.end(), before);
	other.sides.erase(std::unique(other.sides.begin(), other.sides.end(), same), other.sides.end());

	count++;
}

void Skin::gather(const Lattice &lattice, const Colliders &colliders, Bodies &bodies,
                  float seconds) {
	count = 0;
	radius = colliders.radius;
	tick = seconds;

	if (lattice.triangles.empty() || radius <= 0.0f)
		return;

	for (const Colliders::Near &other : colliders.nearby())
		add(lattice, *other.shape, nullptr, other.centre);

	for (Body &body : bodies.list)
		for (const Shape &shape : body.shapes)
			add(lattice, shape, &body, {});
}

void Skin::place(const Near &other, Vec3 &centre, Axes &turn) {
	if (!other.body) {
		centre = other.centre;
		turn = {};

		return;
	}

	const Shape &shape = *other.shape;
	const Vec3 own = {static_cast<float>(shape.centre[0]), static_cast<float>(shape.centre[1]),
	                  static_cast<float>(shape.centre[2])};

	turn = other.body->axes;
	centre = other.body->position + turn.out(own);
}

void Skin::push(Lattice &lattice) {
	for (size_t i = 0; i < count; i++) {
		const Near &other = near[i];

		Vec3 centre;
		Axes turn;

		place(other, centre, turn);

		const Grip &grip = other.body ? other.body->grip : other.shape->grip;

		for (const Corner &corner : other.shape->corners)
			touch_corner(lattice, other, turn, centre, corner, grip);

		edges.clear();
		for (const Edge &edge : other.shape->edges)
			edges.push_back({centre + turn.out(edge.from), centre + turn.out(edge.to),
			                 turn.out(edge.left), turn.out(edge.right)});

		for (const Side &side : other.sides)
			touch_side(lattice, other, turn, centre, side, grip);
	}
}

void Skin::touch_corner(Lattice &lattice, const Near &other, const Axes &turn, Vec3 centre,
                        const Corner &corner, const Grip &grip) const {
	const Vec3 at = centre + turn.out(corner.at);
	const Vec3 inner = centre + turn.out(corner.inner);

	Body *body = other.body;
	const Vec3 speed = body ? body->velocity + cross(body->spin, at - body->position) : Vec3{};

	const float round = other.shape->round;

	int32_t crossed = -1;
	float first = INFINITY;

	int32_t nearest = -1;
	float least = INFINITY;
	Vec3 closest;

	const Vec3 low = lowest(at, inner);
	const Vec3 high = highest(at, inner);

	for (const int32_t id : other.triangles) {
		const Triangle &triangle = lattice.triangles[id];

		const Vec3 a = lattice.position[triangle.a];
		const Vec3 b = lattice.position[triangle.b];
		const Vec3 c = lattice.position[triangle.c];

		const Vec3 skin = (lattice.velocity[triangle.a] + lattice.velocity[triangle.b] +
		                   lattice.velocity[triangle.c]) *
		                  (1.0f / 3.0f);
		const Vec3 closing = speed - skin;

		const float margin = radius + round + length(closing) * DT;
		if (apart(low, high, lowest(a, lowest(b, c)), highest(a, highest(b, c)), margin) ||
		    is_torn(triangle, lattice.beams))
			continue;

		float share = 0.0f;
		if (crosses(inner, at + closing * DT, a, b, c, share) && share < first) {
			first = share;
			crossed = id;
		}

		bool on_face = false;
		const Vec3 w = weights_at(at, a, b, c, on_face);

		const Vec3 spot = a * w.x + b * w.y + c * w.z;
		const float distance = length(at - spot);
		if (distance < least && distance - round < margin) {
			least = distance;
			nearest = id;
			closest = spot;
		}
	}

	const int32_t chosen = crossed >= 0 ? crossed : nearest;
	if (chosen < 0)
		return;

	const Triangle &triangle = lattice.triangles[chosen];

	const Vec3 a = lattice.position[triangle.a];
	const Vec3 b = lattice.position[triangle.b];
	const Vec3 c = lattice.position[triangle.c];

	Vec3 face = cross(b - a, c - a);
	const float area = length(face);
	if (area <= MIN_LENGTH * MIN_LENGTH)
		return;

	face = face * ((dot(inner - a, face) >= 0.0f ? 1.0f : -1.0f) / area);

	Vec3 normal = face;
	float gap = dot(at - a, face);

	if (crossed < 0) {
		Vec3 ignored;
		if (round == 0.0f &&
		    surface_distance(*other.shape, turn.in(closest - centre), 0.0f, ignored) < 0.0f)
			return;

		gap = length(at - closest);
		if (gap > MIN_LENGTH)
			normal = (at - closest) * (1.0f / gap);
	}

	bool on_face = false;
	const Vec3 w = weights_at(at, a, b, c, on_face);

	const float thickness = reach_of(triangle, radius);
	const Spot spot = {{triangle.a, triangle.b, triangle.c}, {w.x, w.y, w.z}};

	press(lattice, body, spot, normal, thickness - (gap - round), grip);
}

void Skin::touch_side(Lattice &lattice, const Near &other, const Axes &turn, Vec3 centre,
                      const Side &side, const Grip &grip) const {
	if (side.beam >= 0 && lattice.beams[side.beam].broken)
		return;

	const Vec3 a = lattice.position[side.a];
	const Vec3 b = lattice.position[side.b];
	const Vec3 span = b - a;

	const float margin = radius + SLACK;
	const Vec3 reach = other.shape->reach + Vec3{margin, margin, margin};

	const Vec3 wide = spread(turn, reach);
	if (apart(lowest(a, b), highest(a, b), centre - wide, centre + wide, 0.0f))
		return;

	const float thickness = std::min(radius, 0.5f * side.shortest);

	struct Deep {
		Vec3 normal;
		float along;
		float gap;
	};

	Deep deep[MAX_DEEP];
	int found = 0;
	float shallowest = -INFINITY;

	for (const Edge &edge : edges) {
		const Vec3 along = edge.to - edge.from;

		float s = 0.0f;
		float t = 0.0f;
		if (!closest_inside(edge.from, along, a, span, s, t))
			continue;

		Vec3 out = cross(along, span);
		out = out * (1.0f / length(out));
		if (dot(out, edge.left + edge.right) < 0.0f)
			out = out * -1.0f;

		const Vec3 axis = cross(edge.left, edge.right);
		if (dot(cross(edge.left, out), axis) < -CONE || dot(cross(out, edge.right), axis) < -CONE)
			continue;

		const Vec3 point = edge.from + along * s;
		const Vec3 spot = a + span * t;

		const float gap = dot(spot - point, out);
		if (gap >= 0.0f) {
			press(lattice, other.body, {{side.a, side.b, side.a}, {1.0f - t, t, 0.0f}}, out * -1.0f,
			      thickness - gap, grip);

			continue;
		}

		Vec3 ignored;
		if (gap < -DEEPEST || found == MAX_DEEP ||
		    surface_distance(*other.shape, turn.in(spot - centre), 0.0f, ignored) >= 0.0f)
			continue;

		deep[found++] = {out * -1.0f, t, gap};
		shallowest = std::max(shallowest, gap);
	}

	for (int i = 0; i < found; i++) {
		if (deep[i].gap < shallowest - SAME_DEPTH)
			continue;

		const float t = deep[i].along;
		press(lattice, other.body, {{side.a, side.b, side.a}, {1.0f - t, t, 0.0f}}, deep[i].normal,
		      thickness - deep[i].gap, grip);
	}
}

void Skin::press(Lattice &lattice, Body *body, const Spot &spot, Vec3 normal, float depth,
                 const Grip &grip) const {
	Vec3 point;
	float share = 0.0f;
	float rough = 0.0f;

	const bool wall =
	    lattice.fixed[spot.node[0]] && lattice.fixed[spot.node[1]] && lattice.fixed[spot.node[2]];

	for (int i = 0; i < 3; i++) {
		point = point + lattice.position[spot.node[i]] * spot.share[i];

		share += spot.share[i] * spot.share[i] * (wall ? 0.0f : lattice.inv_mass[spot.node[i]]);
		rough += spot.share[i] * lattice.grip[spot.node[i]];
	}

	if (share <= 0.0f && (!body || body->inv_mass <= 0.0f))
		return;

	const Vec3 arm = body ? point - body->position : Vec3{};

	const auto relative_now = [&] {
		Vec3 skin;
		for (int i = 0; i < 3; i++)
			skin = skin + lattice.velocity[spot.node[i]] * spot.share[i];

		const Vec3 speed = body ? body->velocity + cross(body->spin, arm) : Vec3{};

		return speed - skin;
	};

	float target = std::min(depth / DT, PUSH_OUT_SPEED);
	if (body && depth > 0.0f)
		target = std::min(depth * PUSH_OUT_SHARE / tick, PUSH_OUT_SPEED);

	if (!(dot(relative_now(), normal) < target))
		return;

	const auto give = [&](Vec3 pushed) {
		return body ? pushed * share + body->give(arm, pushed) : pushed * share;
	};

	const auto apply = [&](Vec3 impulse) {
		for (int i = 0; i < 3; i++) {
			const int32_t node = spot.node[i];
			lattice.velocity[node] =
			    lattice.velocity[node] -
			    impulse * (spot.share[i] * (wall ? 0.0f : lattice.inv_mass[node]));
		}

		if (!body)
			return;

		body->velocity = body->velocity + impulse * body->inv_mass;
		body->spin = body->spin + body->turn(cross(arm, impulse));

		body->impulse = body->impulse + impulse;
		body->twist = body->twist + cross(arm, impulse);
	};

	push_held(share > 0.0f ? body : nullptr, normal, target, grip.scaled(rough), relative_now, give,
	          apply);
}
