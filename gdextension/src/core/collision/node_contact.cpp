#include "core/collision/node_contact.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"

#include <algorithm>
#include <iterator>

namespace {
constexpr float SKIN = 0.05f; // Extra distance for listing pairs

constexpr float LOOK_STEPS = 4.0f; // How far ahead fast bodies look
constexpr float MAX_MARGIN = 0.5f;

constexpr int PASSES = 2;
constexpr int MAX_CELLS = 32;

constexpr float MIN_AREA = MIN_LENGTH * MIN_LENGTH;
constexpr float MAX_SIZE = 10000.0f;

Vec3 lowest_of(Vec3 a, Vec3 b) {
	return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

Vec3 highest_of(Vec3 a, Vec3 b) {
	return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

bool within(Vec3 p, Vec3 low, Vec3 high, float gap) {
	return p.x >= low.x - gap && p.y >= low.y - gap && p.z >= low.z - gap && p.x <= high.x + gap &&
	       p.y <= high.y + gap && p.z <= high.z + gap;
}
} // namespace

bool NodeContact::resolve(Lattice &nodes, Lattice &faces, float radius) {
	relisted = false;

	if (faces.triangles.empty() || nodes.position.empty() || radius <= 0.0f)
		return false;

	from = &nodes;
	onto = &faces;

	shift = {static_cast<float>(from->origin[0] - onto->origin[0]),
	         static_cast<float>(from->origin[1] - onto->origin[1]),
	         static_cast<float>(from->origin[2] - onto->origin[2])};

	first = own() ? 0 : static_cast<int32_t>(onto->position.size());
	tick++;

	const bool current = home.size() == first + from->position.size() &&
	                     built_triangles == onto->triangles.size() && built_radius == radius;

	if (!current || measure()) {
		if (!rebuild(radius))
			return false;

		measure();
		relisted = true;
	}

	for (size_t i = 0; i < onto->triangles.size(); i++) {
		const Triangle &triangle = onto->triangles[i];

		face_travel[i] = travel[triangle.a] + travel[triangle.b] + travel[triangle.c];
		face_ahead[i] = ahead[triangle.a] + ahead[triangle.b] + ahead[triangle.c];
	}

	hot.clear();

	const int32_t count = static_cast<int32_t>(pairs.size());
	for (int32_t i = 0; i < count; i++) {
		Pair &pair = pairs[i];
		const int32_t point = first + pair.node;

		if (ahead[point] + face_ahead[pair.triangle] < pair.wake)
			continue;

		const float moving =
		    face_ahead[pair.triangle] - face_travel[pair.triangle] + ahead[point] - travel[point];

		if (touch(pair, radius, moving)) {
			hot.push_back(i);
			pair.wake = 0.0f;
		} else
			pair.wake += travel[point] + face_travel[pair.triangle];
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (const int32_t i : hot)
			touch(pairs[i], radius, INFINITY);

	return true;
}

Vec3 NodeContact::Frame::local(Vec3 p) const {
	const Vec3 offset = p - centre;

	return {dot(offset, x), dot(offset, y), dot(offset, z)};
}

Vec3 NodeContact::point_at(int32_t point) const {
	return point < first ? onto->position[point] : node_at(point - first);
}

Vec3 NodeContact::speed_at(int32_t point) const {
	return point < first ? onto->velocity[point] : from->velocity[point - first];
}

NodeContact::Frame NodeContact::frame_at(Vec3 centre, float time) const {
	const auto at = [&](int32_t node) {
		return onto->position[node] + onto->velocity[node] * time;
	};

	Frame frame = {centre, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

	const Vec3 one = at(anchors[1]) - at(anchors[0]);
	const Vec3 two = at(anchors[2]) - at(anchors[0]);
	const Vec3 three = cross(one, two);

	if (length(one) > MIN_LENGTH && length(three) > MIN_LENGTH) {
		frame.x = one * (1.0f / length(one));
		frame.z = three * (1.0f / length(three));
		frame.y = cross(frame.z, frame.x);
	}

	return frame;
}

bool NodeContact::measure() {
	const size_t count = onto->position.size();

	Vec3 place;
	Vec3 drift;

	for (size_t i = 0; i < count; i++) {
		place = place + onto->position[i];
		drift = drift + onto->velocity[i];
	}

	place = place * (1.0f / count);
	drift = drift * (DT / count);

	const Frame now = frame_at(place, 0.0f);
	const Frame next = frame_at(place + drift, DT);

	float most = 0.0f;
	bool entered = false;

	Vec3 low = {INFINITY, INFINITY, INFINITY};
	Vec3 high = low * -1.0f;

	const int32_t points = static_cast<int32_t>(home.size());
	for (int32_t i = 0; i < points; i++) {
		const Vec3 here = now.local(point_at(i));
		const Vec3 there = next.local(point_at(i) + speed_at(i) * DT);

		travel[i] += length(here - last[i]);
		last[i] = here;

		ahead[i] = travel[i] + length(there - here);

		if (i < first) {
			low = lowest_of(low, there);
			high = highest_of(high, there);
		} else if (!own() && !listed[i - first]) {
			entered = entered || within(there, low, high, pad);

			continue;
		}

		most = std::max(most, length(there - home[i]));
	}

	return entered || 2.0f * most > margin;
}

bool NodeContact::rebuild(float radius) {
	const std::vector<Vec3> &faces = onto->position;

	const int32_t face_count = static_cast<int32_t>(faces.size());
	const int32_t count = static_cast<int32_t>(from->position.size());

	Vec3 face_low = faces[0];
	Vec3 face_high = faces[0];
	for (const Vec3 &p : faces) {
		if (!(length(p - faces[0]) < MAX_SIZE)) {
			home.clear();

			return false;
		}

		face_low = lowest_of(face_low, p);
		face_high = highest_of(face_high, p);
	}

	const auto farthest = [&](const auto &score) {
		int32_t best = 0;
		for (int32_t i = 1; i < face_count; i++)
			if (score(faces[i]) > score(faces[best]))
				best = i;

		return best;
	};

	const Vec3 middle = (face_low + face_high) * 0.5f;

	anchors[0] = farthest([&](Vec3 p) { return length(p - middle); });
	anchors[1] = farthest([&](Vec3 p) { return length(p - faces[anchors[0]]); });
	anchors[2] = farthest([&](Vec3 p) {
		return length(cross(faces[anchors[1]] - faces[anchors[0]], p - faces[anchors[0]]));
	});

	Vec3 sum;
	Vec3 drift;
	for (int32_t i = 0; i < face_count; i++) {
		sum = sum + faces[i];
		drift = drift + onto->velocity[i];
	}

	const Frame frame = frame_at(sum * (1.0f / face_count), 0.0f);
	drift = drift * (1.0f / face_count);

	margin = SKIN;
	if (!own()) {
		float fastest = 0.0f;

		for (int32_t i = 0; i < count; i++)
			fastest = std::max(fastest, length(from->velocity[i] - drift));

		for (int32_t i = 0; i < face_count; i++)
			fastest = std::max(fastest, length(onto->velocity[i] - drift));

		margin = std::clamp(LOOK_STEPS * fastest * DT, SKIN, MAX_MARGIN);
	}

	float longest = 0.0f;

	if (!own())
		for (const Triangle &triangle : from->triangles) {
			if (is_torn(triangle, from->beams))
				continue;

			const Vec3 a = from->position[triangle.a];
			const Vec3 b = from->position[triangle.b];
			const Vec3 c = from->position[triangle.c];

			longest = std::max({longest, length(b - a), length(c - b), length(a - c)});
		}

	pad = margin + radius + longest;

	home.resize(first + count);

	Vec3 local_low = {INFINITY, INFINITY, INFINITY};
	Vec3 local_high = local_low * -1.0f;

	for (int32_t i = 0; i < first + count; i++) {
		home[i] = frame.local(point_at(i));

		if (i < first) {
			local_low = lowest_of(local_low, home[i]);
			local_high = highest_of(local_high, home[i]);
		}
	}

	last = home;

	travel.assign(first + count, 0.0f);
	ahead.assign(first + count, 0.0f);

	face_travel.resize(onto->triangles.size());
	face_ahead.resize(onto->triangles.size());

	listed.assign(count, 1);
	near.clear();

	for (int32_t i = 0; i < count; i++) {
		if (!own() && !within(home[first + i], local_low, local_high, pad))
			listed[i] = 0;
		else
			near.push_back(i);
	}

	recent.clear();
	std::copy_if(pairs.begin(), pairs.end(), std::back_inserter(recent),
	             [&](const Pair &pair) { return pair.seen >= tick - 1; });
	pairs.clear();

	built_triangles = onto->triangles.size();
	built_radius = radius;

	if (near.empty())
		return true;

	Vec3 low = node_at(near[0]);
	Vec3 high = low;
	for (const int32_t i : near) {
		const Vec3 p = node_at(i);
		if (!(length(p - node_at(near[0])) < MAX_SIZE)) {
			home.clear();

			return false;
		}

		low = lowest_of(low, p);
		high = highest_of(high, p);
	}

	const float smallest = 2.0f * (radius + margin);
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
	cell_nodes.resize(near.size());

	for (const int32_t i : near)
		cell_start[cell_of(node_at(i))]++;

	for (size_t i = 1; i < cell_start.size(); i++)
		cell_start[i] += cell_start[i - 1];

	for (size_t i = near.size(); i-- > 0;)
		cell_nodes[--cell_start[cell_of(node_at(near[i]))]] = near[i];

	size_t old = 0;

	for (size_t index = 0; index < onto->triangles.size(); index++) {
		const Triangle &triangle = onto->triangles[index];

		if (is_torn(triangle, onto->beams))
			continue;

		const int32_t id = static_cast<int32_t>(index);
		while (old < recent.size() && recent[old].triangle < id)
			old++;

		const Vec3 a = faces[triangle.a];
		const Vec3 b = faces[triangle.b];
		const Vec3 c = faces[triangle.c];

		const float reach = reach_of(triangle, radius);
		const float gap = reach + margin;
		const Vec3 wide = {gap, gap, gap};

		const Vec3 start = lowest_of(a, lowest_of(b, c)) - wide;
		const Vec3 end = highest_of(a, highest_of(b, c)) + wide;

		if (end.x < low.x || end.y < low.y || end.z < low.z || start.x > high.x ||
		    start.y > high.y || start.z > high.z)
			continue;

		Vec3 face = cross(b - a, c - a);
		const float area = length(face);
		face = area > MIN_AREA ? face * (1.0f / area) : Vec3{};

		for (int x = column(start.x, low.x, width.x, size_x);
		     x <= column(end.x, low.x, width.x, size_x); x++) {

			for (int y = column(start.y, low.y, width.y, size_y);
			     y <= column(end.y, low.y, width.y, size_y); y++) {

				for (int z = column(start.z, low.z, width.z, size_z);
				     z <= column(end.z, low.z, width.z, size_z); z++) {

					const int cell = (x * size_y + y) * size_z + z;

					for (int32_t k = cell_start[cell]; k < cell_start[cell + 1]; k++) {
						const int32_t node = cell_nodes[k];

						if (own() &&
						    (node == triangle.a || node == triangle.b || node == triangle.c))
							continue;

						const Vec3 p = node_at(node);
						if (p.x < start.x || p.y < start.y || p.z < start.z || p.x > end.x ||
						    p.y > end.y || p.z > end.z)
							continue;

						if (std::fabs(dot(p - a, face)) >= gap)
							continue;

						bool on_face = false;
						const Vec3 w = weights_at(p, a, b, c, on_face);

						const float distance = length(p - (a * w.x + b * w.y + c * w.z));
						if (distance >= gap)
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

	return true;
}

bool NodeContact::touch(Pair &pair, float radius, float moving) const {
	const Triangle &triangle = onto->triangles[pair.triangle];
	pair.wake = INFINITY;

	if (is_torn(triangle, onto->beams))
		return false;

	const Vec3 p = node_at(pair.node);

	const Vec3 a = onto->position[triangle.a];
	const Vec3 b = onto->position[triangle.b];
	const Vec3 c = onto->position[triangle.c];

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

	Vec3 &node_v = from->velocity[pair.node];

	Vec3 &a_v = onto->velocity[triangle.a];
	Vec3 &b_v = onto->velocity[triangle.b];
	Vec3 &c_v = onto->velocity[triangle.c];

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

	const float node_m = from->give(pair.node);

	const bool wall = onto->fixed[triangle.a] && onto->fixed[triangle.b] && onto->fixed[triangle.c];

	const float a_m = wall ? 0.0f : onto->inv_mass[triangle.a];
	const float b_m = wall ? 0.0f : onto->inv_mass[triangle.b];
	const float c_m = wall ? 0.0f : onto->inv_mass[triangle.c];

	const float give = node_m + w.x * w.x * a_m + w.y * w.y * b_m + w.z * w.z * c_m;
	if (give <= 0.0f)
		return false;

	Vec3 after = relative;
	contact(after, normal, depth, Grip{}.scaled(from->grip[pair.node]), BODY_PUSH_SPEED);

	const Vec3 impulse = (after - relative) * (1.0f / give);

	node_v = node_v + impulse * node_m;

	a_v = a_v - impulse * (w.x * a_m);
	b_v = b_v - impulse * (w.y * b_m);
	c_v = c_v - impulse * (w.z * c_m);

	return true;
}