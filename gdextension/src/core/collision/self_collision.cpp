#include "core/collision/self_collision.h"

#include "core/collision/contact.h"
#include "core/common/constants.h"

#include <algorithm>
#include <iterator>
#include <numeric>

namespace {
constexpr float SKIN = 0.05f; // Extra distance for listing pairs

constexpr float SELF_PUSH_SPEED = 3.0f;
constexpr float SELF_RECOVER = 0.1f; // Fix 10% of overlap per step

constexpr int PASSES = 2;
constexpr int MAX_CELLS = 32;

constexpr float MIN_AREA = MIN_LENGTH * MIN_LENGTH;
constexpr float MAX_SIZE = 10000.0f;

// Closest spot and each corner's share
Vec3 weights_at(Vec3 p, Vec3 a, Vec3 b, Vec3 c, bool &on_face) {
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
float reach_of(const Triangle &triangle, float radius) {
	return std::min(radius, 0.5f * triangle.shortest);
}

Vec3 lowest_of(Vec3 a, Vec3 b) {
	return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

Vec3 highest_of(Vec3 a, Vec3 b) {
	return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}
} // namespace

void SelfCollision::resolve(Lattice &lattice, float radius, float friction) {
	if (lattice.triangles.empty() || radius <= 0.0f)
		return;

	tick++;

	const bool current = home.size() == lattice.position.size() &&
	                     built_triangles == lattice.triangles.size() && built_radius == radius;

	if (!current || 2.0f * measure(lattice) > SKIN) {
		if (!rebuild(lattice, radius))
			return;

		measure(lattice);
	}

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		const Triangle &triangle = lattice.triangles[i];

		face_travel[i] = travel[triangle.a] + travel[triangle.b] + travel[triangle.c];
		face_ahead[i] = ahead[triangle.a] + ahead[triangle.b] + ahead[triangle.c];
	}

	hot.clear();

	const int32_t count = static_cast<int32_t>(pairs.size());
	for (int32_t i = 0; i < count; i++) {
		Pair &pair = pairs[i];

		if (ahead[pair.node] + face_ahead[pair.triangle] < pair.wake)
			continue;

		const float moving = face_ahead[pair.triangle] - face_travel[pair.triangle] +
		                     ahead[pair.node] - travel[pair.node];

		if (touch(lattice, pair, radius, friction, moving)) {
			hot.push_back(i);
			pair.wake = 0.0f;
		} else
			pair.wake += travel[pair.node] + face_travel[pair.triangle];
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (const int32_t i : hot)
			touch(lattice, pairs[i], radius, friction, INFINITY);
}

Vec3 SelfCollision::Frame::local(Vec3 p) const {
	const Vec3 offset = p - centre;

	return {dot(offset, x), dot(offset, y), dot(offset, z)};
}

SelfCollision::Frame SelfCollision::frame_at(const Lattice &lattice, Vec3 centre,
                                             float time) const {
	const auto at = [&](int32_t node) {
		return lattice.position[node] + lattice.velocity[node] * time;
	};

	Frame frame = {centre, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

	const Vec3 first = at(anchors[1]) - at(anchors[0]);
	const Vec3 second = at(anchors[2]) - at(anchors[0]);
	const Vec3 third = cross(first, second);

	if (length(first) > MIN_LENGTH && length(third) > MIN_LENGTH) {
		frame.x = first * (1.0f / length(first));
		frame.z = third * (1.0f / length(third));
		frame.y = cross(frame.z, frame.x);
	}

	return frame;
}

float SelfCollision::measure(const Lattice &lattice) {
	const size_t count = lattice.position.size();

	Vec3 place;
	Vec3 drift;

	for (size_t i = 0; i < count; i++) {
		place = place + lattice.position[i];
		drift = drift + lattice.velocity[i];
	}

	place = place * (1.0f / count);
	drift = drift * (DT / count);

	const Frame now = frame_at(lattice, place, 0.0f);
	const Frame next = frame_at(lattice, place + drift, DT);

	float most = 0.0f;
	for (size_t i = 0; i < count; i++) {
		const Vec3 here = now.local(lattice.position[i]);
		const Vec3 there = next.local(lattice.position[i] + lattice.velocity[i] * DT);

		travel[i] += length(here - last[i]);
		last[i] = here;

		ahead[i] = travel[i] + length(there - here);
		most = std::max(most, length(there - home[i]));
	}

	return most;
}

bool SelfCollision::rebuild(const Lattice &lattice, float radius) {
	const std::vector<Vec3> &position = lattice.position;
	const int32_t count = static_cast<int32_t>(position.size());

	Vec3 low = position[0];
	Vec3 high = position[0];
	for (const Vec3 &p : position) {
		if (!(length(p - position[0]) < MAX_SIZE)) {
			home.clear();
			return false;
		}

		low = lowest_of(low, p);
		high = highest_of(high, p);
	}

	recent.clear();
	std::copy_if(pairs.begin(), pairs.end(), std::back_inserter(recent),
	             [&](const Pair &pair) { return pair.seen >= tick - 1; });
	pairs.clear();

	const float smallest = 2.0f * (radius + SKIN);
	const Vec3 width =
	    highest_of((high - low) * (1.0f / MAX_CELLS), {smallest, smallest, smallest});

	const int size_x = static_cast<int>((high.x - low.x) / width.x) + 1;
	const int size_y = static_cast<int>((high.y - low.y) / width.y) + 1;
	const int size_z = static_cast<int>((high.z - low.z) / width.z) + 1;

	const auto column = [](float value, float start, float step, int size) {
		return std::clamp(static_cast<int>((value - start) / step), 0, size - 1);
	};

	const auto cell_of = [&](Vec3 p) {
		return (column(p.x, low.x, width.x, size_x) * size_y +
		        column(p.y, low.y, width.y, size_y)) *
		           size_z +
		       column(p.z, low.z, width.z, size_z);
	};

	cell_start.assign(size_x * size_y * size_z + 1, 0);
	cell_nodes.resize(count);

	for (const Vec3 &p : position)
		cell_start[cell_of(p)]++;

	for (size_t i = 1; i < cell_start.size(); i++)
		cell_start[i] += cell_start[i - 1];

	for (int32_t i = count - 1; i >= 0; i--)
		cell_nodes[--cell_start[cell_of(position[i])]] = i;

	size_t old = 0;

	for (size_t index = 0; index < lattice.triangles.size(); index++) {
		const Triangle &triangle = lattice.triangles[index];

		if (is_torn(triangle, lattice.beams))
			continue;

		const int32_t id = static_cast<int32_t>(index);
		while (old < recent.size() && recent[old].triangle < id)
			old++;

		const Vec3 a = position[triangle.a];
		const Vec3 b = position[triangle.b];
		const Vec3 c = position[triangle.c];

		const float reach = reach_of(triangle, radius);
		const float margin = reach + SKIN;
		const Vec3 pad = {margin, margin, margin};

		const Vec3 from = lowest_of(a, lowest_of(b, c)) - pad;
		const Vec3 to = highest_of(a, highest_of(b, c)) + pad;

		Vec3 face = cross(b - a, c - a);
		const float area = length(face);
		face = area > MIN_AREA ? face * (1.0f / area) : Vec3{};

		for (int x = column(from.x, low.x, width.x, size_x);
		     x <= column(to.x, low.x, width.x, size_x); x++) {

			for (int y = column(from.y, low.y, width.y, size_y);
			     y <= column(to.y, low.y, width.y, size_y); y++) {

				for (int z = column(from.z, low.z, width.z, size_z);
				     z <= column(to.z, low.z, width.z, size_z); z++) {

					const int cell = (x * size_y + y) * size_z + z;

					for (int32_t k = cell_start[cell]; k < cell_start[cell + 1]; k++) {
						const int32_t node = cell_nodes[k];

						if (node == triangle.a || node == triangle.b || node == triangle.c)
							continue;

						const Vec3 p = position[node];
						if (p.x < from.x || p.y < from.y || p.z < from.z || p.x > to.x ||
						    p.y > to.y || p.z > to.z)
							continue;

						if (std::fabs(dot(p - a, face)) >= margin)
							continue;

						bool on_face = false;
						const Vec3 w = weights_at(p, a, b, c, on_face);

						const float distance = length(p - (a * w.x + b * w.y + c * w.z));
						if (distance >= margin)
							continue;

						Pair pair = {node, id, distance - reach, 0, 0.0f};
						for (size_t i = old; i < recent.size() && recent[i].triangle == id; i++) {
							if (recent[i].node == node) {
								pair.seen = recent[i].seen;
								pair.side = recent[i].side;
							}
						}

						pairs.push_back(pair);
					}
				}
			}
		}
	}

	const auto farthest = [&](const auto &score) {
		int32_t best = 0;
		for (int32_t i = 1; i < count; i++)
			if (score(position[i]) > score(position[best]))
				best = i;

		return best;
	};

	const Vec3 middle = (low + high) * 0.5f;

	anchors[0] = farthest([&](Vec3 p) { return length(p - middle); });
	anchors[1] = farthest([&](Vec3 p) { return length(p - position[anchors[0]]); });
	anchors[2] = farthest([&](Vec3 p) {
		return length(cross(position[anchors[1]] - position[anchors[0]], p - position[anchors[0]]));
	});

	const Vec3 sum = std::accumulate(position.begin(), position.end(), Vec3{});
	const Frame frame = frame_at(lattice, sum * (1.0f / count), 0.0f);

	home.resize(count);
	for (int32_t i = 0; i < count; i++)
		home[i] = frame.local(position[i]);

	last = home;

	travel.assign(count, 0.0f);
	ahead.assign(count, 0.0f);

	face_travel.resize(lattice.triangles.size());
	face_ahead.resize(lattice.triangles.size());

	built_triangles = lattice.triangles.size();
	built_radius = radius;

	return true;
}

bool SelfCollision::touch(Lattice &lattice, Pair &pair, float radius, float friction,
                          float moving) const {
	const Triangle &triangle = lattice.triangles[pair.triangle];
	pair.wake = INFINITY;

	if (is_torn(triangle, lattice.beams))
		return false;

	const Vec3 p = lattice.position[pair.node];

	const Vec3 a = lattice.position[triangle.a];
	const Vec3 b = lattice.position[triangle.b];
	const Vec3 c = lattice.position[triangle.c];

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

	Vec3 &node_v = lattice.velocity[pair.node];

	Vec3 &a_v = lattice.velocity[triangle.a];
	Vec3 &b_v = lattice.velocity[triangle.b];
	Vec3 &c_v = lattice.velocity[triangle.c];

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
		depth *= SELF_RECOVER;

	if (!(dot(relative, normal) < std::min(depth / DT, SELF_PUSH_SPEED)))
		return false;

	const float node_m = lattice.inv_mass[pair.node];

	const float a_m = lattice.inv_mass[triangle.a];
	const float b_m = lattice.inv_mass[triangle.b];
	const float c_m = lattice.inv_mass[triangle.c];

	const float give = node_m + w.x * w.x * a_m + w.y * w.y * b_m + w.z * w.z * c_m;

	Vec3 after = relative;
	contact(after, normal, depth, friction, SELF_PUSH_SPEED);

	const Vec3 impulse = (after - relative) * (1.0f / give);

	node_v = node_v + impulse * node_m;

	a_v = a_v - impulse * (w.x * a_m);
	b_v = b_v - impulse * (w.y * b_m);
	c_v = c_v - impulse * (w.z * c_m);

	return true;
}