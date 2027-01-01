#include "core/collision/body_contact.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"
#include "core/common/workers.h"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace {
constexpr int PASSES = 2;
constexpr int PARTS = 12;

constexpr int PATCH = 16;
constexpr int SPIN_STEPS = 32;

constexpr float SKIN = 0.05f; // Extra distance for listing pairs
constexpr float ROOM = 0.1f;
constexpr float SPARE = 0.5f * SKIN;

constexpr float LOOK_STEPS = 8.0f; // How far ahead fast bodies look
constexpr float MAX_MARGIN = 0.5f;

constexpr float MAX_SPIN = 1000.0f;

Vec3 lowest_of(Vec3 a, Vec3 b) {
	return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

Vec3 highest_of(Vec3 a, Vec3 b) {
	return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

float apart_by(Vec3 low, Vec3 high, Vec3 other_low, Vec3 other_high) {
	const Vec3 gap = highest_of(highest_of(low - other_high, other_low - high), {});

	return length(gap);
}

bool overlap(Vec3 low, Vec3 high, Vec3 other_low, Vec3 other_high, float gap) {
	return low.x - gap <= other_high.x && high.x + gap >= other_low.x &&
	       low.y - gap <= other_high.y && high.y + gap >= other_low.y &&
	       low.z - gap <= other_high.z && high.z + gap >= other_low.z;
}

struct Item {
	int32_t piece;
	int32_t index;

	Vec3 middle;
};

void split(std::vector<Item> &items, size_t first, size_t last, std::vector<size_t> &ends) {
	if (last - first <= PATCH) {
		ends.push_back(last);

		return;
	}

	Vec3 low = items[first].middle;
	Vec3 high = low;
	for (size_t i = first; i < last; i++) {
		low = lowest_of(low, items[i].middle);
		high = highest_of(high, items[i].middle);
	}

	const Vec3 size = high - low;
	const int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;

	const auto along = [axis](const Item &item) {
		return axis == 0 ? item.middle.x : axis == 1 ? item.middle.y : item.middle.z;
	};

	std::sort(items.begin() + first, items.begin() + last, [&](const Item &x, const Item &y) {
		return std::make_pair(along(x), x.index) < std::make_pair(along(y), y.index);
	});

	const size_t half = first + (last - first) / 2;

	split(items, first, half, ends);
	split(items, half, last, ends);
}

std::vector<size_t> cut(std::vector<Item> &items) {
	std::sort(items.begin(), items.end(), [](const Item &x, const Item &y) {
		return std::tie(x.piece, x.index) < std::tie(y.piece, y.index);
	});

	std::vector<size_t> ends;

	for (size_t first = 0, last = 0; first < items.size(); first = last) {
		while (last < items.size() && items[last].piece == items[first].piece)
			last++;

		split(items, first, last, ends);
	}

	return ends;
}
} // namespace

void BodyContact::resolve(Lattice &mine, Lattice &theirs, float radius) {
	if (radius <= 0.0f || mine.triangles.empty() || theirs.triangles.empty())
		return;

	own = &mine == &theirs;
	tick++;

	const Vec3 shift = {static_cast<float>(theirs.origin[0] - mine.origin[0]),
	                    static_cast<float>(theirs.origin[1] - mine.origin[1]),
	                    static_cast<float>(theirs.origin[2] - mine.origin[2])};

	const bool regroup = stale(my_surface, mine) || (!own && stale(their_surface, theirs));

	if (!regroup && slack > 0.0f && quiet(mine, theirs, shift))
		return;

	const int32_t steps = std::max(tick - checked, 1);

	stretch = static_cast<float>(steps) / std::max(checked_over, 1);
	checked_over = steps;
	checked = tick;
	wound = turn * static_cast<float>(steps);

	if (regroup) {
		keep();
		group(my_surface, mine);

		if (!own)
			group(their_surface, theirs);
	}

	if (own && (regroup || tick - spun_at >= SPIN_STEPS) && mine.piece_nodes.size() > 0) {
		spun_at = tick;

		const Vec3 spin =
		    mine.solid_of(mine.piece_nodes.data(), static_cast<int>(mine.piece_nodes.size())).spin;

		turn = length(spin) < MAX_SPIN ? spin * DT : Vec3{};
	}

	bool outgrown = track(my_surface, mine, {});

	if (!own)
		outgrown = track(their_surface, theirs, shift) || outgrown;

	if (regroup || outgrown)
		pair_up(radius);

	const Surface &other = own ? my_surface : their_surface;
	const float turned = length(turn);

	due.clear();

	const int32_t count = static_cast<int32_t>(near.size());
	for (int32_t k = 0; k < count; k++) {
		Near &pair = near[k];

		const Patch &a = my_surface.patches[pair.mine];
		const Patch &b = other.patches[pair.theirs];

		const Vec3 apart = a.middle - b.middle;
		const float near_by = radius + std::max(pair.margin, SKIN);

		pair.travel += length(a.moved - b.moved - cross(wound, apart)) + a.moved_spread +
		               b.moved_spread + length(wound) * near_by;
		pair.next = length(a.coming - b.coming - cross(turn, apart)) + a.coming_spread +
		            b.coming_spread + turned * near_by;

		if (pair.travel - pair.listed + pair.next >= pair.margin - spare)
			due.push_back(k);
	}

	const auto relist = [&](size_t first, size_t last) {
		for (size_t i = first; i < last; i++)
			list(near[due[i]], mine, theirs, shift, radius);
	};

	if (due.size() >= PARTS && workers.idle())
		workers.run(PARTS, [&](int part) {
			relist(due.size() * part / PARTS, due.size() * (part + 1) / PARTS);
		});
	else
		relist(0, due.size());

	old_on_mine.clear();
	old_on_theirs.clear();
	old_crosses.clear();

	const auto push_nodes = [&](Lattice &nodes, Lattice &faces, Vec3 offset, int which,
	                            std::vector<NodePair> Near::*close) {
		hot.clear();

		for (int32_t k = 0; k < count; k++) {
			Near &pair = near[k];

			const float by = pair.travel + pair.next;
			if (by < pair.wake[which])
				continue;

			std::vector<NodePair> &found = pair.*close;
			float soonest = INFINITY;

			for (size_t i = 0; i < found.size(); i++) {
				NodePair &node = found[i];

				if (by >= node.wake) {
					if (push_node(nodes, faces, offset, node, radius, pair.next, tick)) {
						hot.push_back({k, static_cast<int32_t>(i)});
						node.wake = 0.0f;
					} else
						node.wake += pair.travel;
				}

				soonest = std::min(soonest, node.wake);
			}

			pair.wake[which] = soonest;
		}

		for (int pass = 1; pass < PASSES; pass++)
			for (const auto &[k, i] : hot)
				push_node(nodes, faces, offset, (near[k].*close)[i], radius, INFINITY, tick);
	};

	push_nodes(theirs, mine, shift, 0, &Near::on_mine);

	if (!own)
		push_nodes(mine, theirs, shift * -1.0f, 1, &Near::on_theirs);

	hot.clear();

	for (int32_t k = 0; k < count; k++) {
		Near &pair = near[k];

		const float by = pair.travel + pair.next;
		if (by < pair.wake[2])
			continue;

		float soonest = INFINITY;

		for (size_t i = 0; i < pair.crosses.size(); i++) {
			Cross &edges = pair.crosses[i];

			if (by >= edges.wake) {
				if (touch(mine, theirs, shift, edges)) {
					hot.push_back({k, static_cast<int32_t>(i)});
					edges.wake = 0.0f;
				} else
					edges.wake += pair.travel;
			}

			soonest = std::min(soonest, edges.wake);
		}

		pair.wake[2] = soonest;
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (const auto &[k, i] : hot)
			touch(mine, theirs, shift, near[k].crosses[i]);

	float unused = SKIN;
	float clear = SKIN;

	for (const Near &pair : near) {
		const float soonest = std::min({pair.wake[0], own ? INFINITY : pair.wake[1], pair.wake[2]});

		unused = std::min(unused, pair.margin - (pair.travel - pair.listed));
		clear = std::min(clear, soonest - pair.travel);
	}

	slack = std::min(unused, clear);
	spare = std::clamp(clear, 0.0f, SPARE);
}

bool BodyContact::quiet(const Lattice &mine, const Lattice &theirs, Vec3 shift) const {
	const Vec3 since = turn * static_cast<float>(tick - checked);

	struct Motion {
		Vec3 moved;
		Vec3 coming;

		float spread;
	};

	const auto motion = [&](const Surface &surface, const Lattice &lattice, Motion &found) {
		if (!std::equal(lattice.origin, lattice.origin + 3, surface.origin))
			return false;

		Vec3 moved;
		Vec3 speed;

		const size_t count = lattice.position.size();
		for (size_t i = 0; i < count; i++) {
			moved = moved + (lattice.position[i] - surface.last[i]);
			speed = speed + lattice.velocity[i];
		}

		found.moved = moved * (1.0f / count);
		found.coming = speed * (DT / count);

		float moved_most = 0.0f;
		float coming_most = 0.0f;

		for (size_t i = 0; i < count; i++) {
			const Vec3 out = lattice.position[i] - surface.centre;

			const Vec3 past =
			    lattice.position[i] - surface.last[i] - found.moved - cross(since, out);
			const Vec3 ahead = lattice.velocity[i] * DT - found.coming - cross(turn, out);

			moved_most = std::max(moved_most, dot(past, past));
			coming_most = std::max(coming_most, dot(ahead, ahead));
		}

		found.spread = std::sqrt(moved_most) + std::sqrt(coming_most);

		return true;
	};

	Motion a;
	if (!motion(my_surface, mine, a))
		return false;

	if (own)
		return 2.0f * a.spread + (length(since) + length(turn)) * my_surface.span < slack;

	Motion b;
	if (length(shift - their_surface.slid) > 0.0f || !motion(their_surface, theirs, b))
		return false;

	return a.spread + b.spread + length(a.moved - b.moved) + length(a.coming - b.coming) < slack;
}

bool BodyContact::stale(const Surface &surface, const Lattice &lattice) const {
	return surface.triangles != lattice.triangles.size() ||
	       surface.last.size() != lattice.position.size() ||
	       surface.pieces != lattice.pieces.size();
}

void BodyContact::group(Surface &surface, const Lattice &lattice) const {
	const int32_t count = static_cast<int32_t>(lattice.position.size());

	const auto piece_of = [&](int32_t node) {
		return lattice.piece_of.size() == lattice.position.size() ? lattice.piece_of[node] : 0;
	};

	surface = Surface{};
	surface.triangles = lattice.triangles.size();
	surface.pieces = lattice.pieces.size();

	surface.last = lattice.position;
	surface.moved.resize(count);
	surface.coming.resize(count);

	std::copy(lattice.origin, lattice.origin + 3, surface.origin);

	std::vector<Item> items;

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		const Triangle &triangle = lattice.triangles[i];

		if (is_torn(triangle, lattice.beams))
			continue;

		const Vec3 sum = lattice.position[triangle.a] + lattice.position[triangle.b] +
		                 lattice.position[triangle.c];

		items.push_back({piece_of(triangle.a), static_cast<int32_t>(i), sum * (1.0f / 3.0f)});
	}

	std::vector<std::vector<int32_t>> faces;
	std::vector<std::vector<int32_t>> corners;
	std::vector<std::vector<int32_t>> tested;

	std::vector<int32_t> face_patch(lattice.triangles.size(), -1);
	std::vector<uint8_t> taken(count, 0);

	std::vector<int32_t> piece;
	std::vector<Vec3> middle;

	size_t first = 0;
	for (const size_t last : cut(items)) {
		faces.emplace_back();
		corners.emplace_back();

		tested.emplace_back();
		piece.push_back(items[first].piece);

		Vec3 sum;

		for (size_t i = first; i < last; i++) {
			const int32_t index = items[i].index;
			const Triangle &triangle = lattice.triangles[index];

			faces.back().push_back(index);
			face_patch[index] = static_cast<int32_t>(faces.size()) - 1;
			sum = sum + items[i].middle;

			for (const int32_t node : {triangle.a, triangle.b, triangle.c})
				corners.back().push_back(node);
		}

		middle.push_back(sum * (1.0f / (last - first)));
		first = last;

		std::sort(faces.back().begin(), faces.back().end());

		std::vector<int32_t> &nodes = corners.back();
		std::sort(nodes.begin(), nodes.end());

		nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());

		for (const int32_t node : nodes)
			if (!taken[node]) {
				taken[node] = 1;
				tested.back().push_back(node);
			}
	}

	const size_t skinned = faces.size();
	std::vector<Item> loose;

	for (int32_t node = 0; node < count; node++) {
		if (taken[node])
			continue;

		int32_t nearest = -1;
		float closest = INFINITY;

		for (size_t i = 0; i < skinned; i++) {
			const float distance = length(lattice.position[node] - middle[i]);

			if (piece[i] == piece_of(node) && distance < closest) {
				nearest = static_cast<int32_t>(i);
				closest = distance;
			}
		}

		if (nearest < 0) {
			loose.push_back({piece_of(node), node, lattice.position[node]});

			continue;
		}

		corners[nearest].push_back(node);
		tested[nearest].push_back(node);
	}

	first = 0;
	for (const size_t last : cut(loose)) {
		faces.emplace_back();
		corners.emplace_back();

		for (size_t i = first; i < last; i++)
			corners.back().push_back(loose[i].index);

		tested.push_back(corners.back());
		first = last;
	}

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		if (face_patch[i] < 0)
			continue;

		const Triangle &triangle = lattice.triangles[i];
		const int32_t around[3] = {triangle.a, triangle.b, triangle.c};

		for (int side = 0; side < 3; side++) {
			const int32_t one = around[side];
			const int32_t two = around[(side + 1) % 3];

			surface.rims.push_back(
			    {std::min(one, two), std::max(one, two), static_cast<int32_t>(i), side});
		}
	}

	std::sort(surface.rims.begin(), surface.rims.end(), [](const Rim &x, const Rim &y) {
		return std::tie(x.a, x.b, x.triangle, x.side) < std::tie(y.a, y.b, y.triangle, y.side);
	});

	std::vector<std::vector<Edge>> edges(faces.size());

	const int32_t rims = static_cast<int32_t>(surface.rims.size());
	for (int32_t begin = 0, end = 0; begin < rims; begin = end) {
		const Rim &rim = surface.rims[begin];

		while (end < rims && surface.rims[end].a == rim.a && surface.rims[end].b == rim.b)
			end++;

		edges[face_patch[rim.triangle]].push_back({rim.a, rim.b, begin, end - begin});
	}

	const auto add = [](auto &list, const auto &some) {
		const int32_t from = static_cast<int32_t>(list.size());
		list.insert(list.end(), some.begin(), some.end());

		return Span{from, static_cast<int32_t>(list.size())};
	};

	surface.patches.resize(faces.size());

	for (size_t i = 0; i < faces.size(); i++) {
		Patch &patch = surface.patches[i];

		patch.nodes = add(surface.nodes, corners[i]);
		patch.tested = add(surface.tested, tested[i]);
		patch.faces = add(surface.faces, faces[i]);
		patch.edges = add(surface.edges, edges[i]);

		patch.room = {{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};

		for (const int32_t node : corners[i]) {
			patch.next_middle = patch.next_middle + lattice.position[node];
			patch.next_coming = patch.next_coming + lattice.velocity[node] * DT;
		}

		patch.next_middle = patch.next_middle * (1.0f / corners[i].size());
		patch.next_coming = patch.next_coming * (1.0f / corners[i].size());
	}
}

bool BodyContact::track(Surface &surface, const Lattice &lattice, Vec3 shift) const {
	const Vec3 jumped = {static_cast<float>(lattice.origin[0] - surface.origin[0]),
	                     static_cast<float>(lattice.origin[1] - surface.origin[1]),
	                     static_cast<float>(lattice.origin[2] - surface.origin[2])};

	const bool recentred = length(jumped) > 0.0f || length(shift - surface.slid) > 0.0f;

	std::copy(lattice.origin, lattice.origin + 3, surface.origin);

	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		const Vec3 p = lattice.position[i];

		surface.moved[i] = p - (surface.last[i] - jumped);
		surface.coming[i] = lattice.velocity[i] * DT;
		surface.last[i] = p;
	}

	bool outgrown = false;

	const Vec3 slid = shift - surface.slid;
	surface.slid = shift;

	Vec3 centre;
	for (const Vec3 &p : lattice.position)
		centre = centre + p;

	surface.centre = centre * (1.0f / count);

	Vec3 lowest = {INFINITY, INFINITY, INFINITY};
	Vec3 highest = lowest * -1.0f;

	for (Patch &patch : surface.patches) {
		patch.middle = patch.next_middle + slid - jumped;
		patch.moved = patch.next_moved * stretch;
		patch.coming = patch.next_coming;

		Vec3 moved;
		Vec3 coming;
		Vec3 sum;

		Vec3 low = {INFINITY, INFINITY, INFINITY};
		Vec3 high = low * -1.0f;

		float moved_most = 0.0f;
		float coming_most = 0.0f;

		for (int32_t k = patch.nodes.first; k < patch.nodes.last; k++) {
			const int32_t i = surface.nodes[k];

			const Vec3 p = lattice.position[i] + shift;
			const Vec3 soon = p + surface.coming[i];

			moved = moved + surface.moved[i];
			coming = coming + surface.coming[i];
			sum = sum + p;

			low = lowest_of(low, lowest_of(p, soon));
			high = highest_of(high, highest_of(p, soon));

			const Vec3 out = p - patch.middle;

			const Vec3 past = surface.moved[i] - patch.moved - cross(wound, out);
			const Vec3 ahead = surface.coming[i] - patch.coming - cross(turn, out);

			moved_most = std::max(moved_most, dot(past, past));
			coming_most = std::max(coming_most, dot(ahead, ahead));
		}

		const float share = 1.0f / (patch.nodes.last - patch.nodes.first);

		patch.next_moved = moved * share;
		patch.next_coming = coming * share;
		patch.next_middle = sum * share;

		patch.now = {low, high};

		lowest = lowest_of(lowest, low);
		highest = highest_of(highest, high);

		patch.moved_spread = std::sqrt(moved_most);
		patch.coming_spread = std::sqrt(coming_most);

		const Box &room = patch.room;
		outgrown = outgrown || low.x < room.low.x || low.y < room.low.y || low.z < room.low.z ||
		           high.x > room.high.x || high.y > room.high.y || high.z > room.high.z;
	}

	surface.span = length(highest - lowest);

	return outgrown || recentred;
}

bool BodyContact::whole(const Surface &surface, const Lattice &lattice, int32_t edge) const {
	const Edge &found = surface.edges[edge];

	for (int32_t k = found.first; k < found.first + found.count; k++)
		if (!is_torn(lattice.triangles[surface.rims[k].triangle], lattice.beams))
			return true;

	return false;
}

void BodyContact::keep() {
	const auto live = [this](auto &to, const auto &from) {
		for (const auto &found : from)
			if (found.seen >= tick - 1)
				to.push_back(found);
	};

	for (const Near &pair : near) {
		live(old_on_mine, pair.on_mine);
		live(old_on_theirs, pair.on_theirs);
		live(old_crosses, pair.crosses);
	}

	near.clear();
}

void BodyContact::pair_up(float radius) {
	const Vec3 spare = {ROOM, ROOM, ROOM};

	for (Surface *surface : {&my_surface, &their_surface})
		for (Patch &patch : surface->patches) {
			const Vec3 lead = patch.next_coming * LOOK_STEPS;

			patch.room = {patch.now.low - spare + lowest_of(lead, {}),
			              patch.now.high + spare + highest_of(lead, {})};
		}

	const Surface &other = own ? my_surface : their_surface;

	std::vector<Near> found;
	found.reserve(near.size());

	size_t old = 0;

	const int32_t mine = static_cast<int32_t>(my_surface.patches.size());
	const int32_t theirs = static_cast<int32_t>(other.patches.size());

	for (int32_t i = 0; i < mine; i++) {
		const Box &room = my_surface.patches[i].room;

		for (int32_t j = own ? i : 0; j < theirs; j++) {
			const Box &next = other.patches[j].room;

			if (!overlap(room.low, room.high, next.low, next.high, radius + SKIN))
				continue;

			while (old < near.size() && std::tie(near[old].mine, near[old].theirs) < std::tie(i, j))
				old++;

			if (old < near.size() && near[old].mine == i && near[old].theirs == j)
				found.push_back(std::move(near[old]));
			else {
				found.emplace_back();
				found.back().mine = i;
				found.back().theirs = j;
			}
		}
	}

	near.swap(found);
}

void BodyContact::list(Near &pair, const Lattice &mine, const Lattice &theirs, Vec3 shift,
                       float radius) const {
	const Surface &other = own ? my_surface : their_surface;

	const Patch &a = my_surface.patches[pair.mine];
	const Patch &b = other.patches[pair.theirs];

	float margin = std::clamp(LOOK_STEPS * pair.next, SKIN, MAX_MARGIN);

	const float between = apart_by(a.now.low, a.now.high, b.now.low, b.now.high);
	const bool clear = between >= radius + margin;

	if (clear)
		margin = between - radius;

	pair.margin = margin;
	pair.listed = pair.travel;
	std::fill(pair.wake, pair.wake + 3, 0.0f);

	std::vector<NodePair> before_mine;
	std::vector<NodePair> before_theirs;
	std::vector<Cross> before;

	before_mine.swap(pair.on_mine);
	before_theirs.swap(pair.on_theirs);
	before.swap(pair.crosses);

	if (clear)
		return;

	const auto remember = [this](NodePair &fresh, const std::vector<NodePair> &from) {
		for (const NodePair &was : from)
			if (was.node == fresh.node && was.triangle == fresh.triangle && was.seen >= tick - 1) {
				fresh.seen = was.seen;
				fresh.side = was.side;
			}
	};

	const auto nodes_on = [&](const Surface &from, const Patch &some, const Lattice &nodes,
	                          Vec3 nodes_at, const Surface &onto, const Patch &skin,
	                          const Lattice &faces, Vec3 faces_at, const std::vector<NodePair> &had,
	                          const std::vector<NodePair> &kept, std::vector<NodePair> &out) {
		const Vec3 across = nodes_at - faces_at;

		for (int32_t f = skin.faces.first; f < skin.faces.last; f++) {
			const int32_t id = onto.faces[f];
			const Triangle &triangle = faces.triangles[id];

			if (is_torn(triangle, faces.beams))
				continue;

			const Vec3 p0 = faces.position[triangle.a];
			const Vec3 p1 = faces.position[triangle.b];
			const Vec3 p2 = faces.position[triangle.c];

			const float reach = reach_of(triangle, radius);
			const float gap = reach + margin;
			const Vec3 wide = {gap, gap, gap};

			const Vec3 start = lowest_of(p0, lowest_of(p1, p2)) - wide;
			const Vec3 end = highest_of(p0, highest_of(p1, p2)) + wide;

			if (!overlap(start + faces_at, end + faces_at, some.now.low, some.now.high, 0.0f))
				continue;

			Vec3 face;
			bool faced = false;

			for (int32_t k = some.tested.first; k < some.tested.last; k++) {
				const int32_t node = from.tested[k];

				if (own && (node == triangle.a || node == triangle.b || node == triangle.c))
					continue;

				const Vec3 p = nodes.position[node] + across;
				if (p.x < start.x || p.y < start.y || p.z < start.z || p.x > end.x || p.y > end.y ||
				    p.z > end.z)
					continue;

				if (!faced) {
					face = cross(p1 - p0, p2 - p0);

					const float area = length(face);
					face = area > MIN_LENGTH * MIN_LENGTH ? face * (1.0f / area) : Vec3{};
					faced = true;
				}

				if (std::fabs(dot(p - p0, face)) >= gap)
					continue;

				bool on_face = false;
				const Vec3 w = weights_at(p, p0, p1, p2, on_face);

				const float distance = length(p - (p0 * w.x + p1 * w.y + p2 * w.z));
				if (distance >= gap)
					continue;

				NodePair fresh = {node, id, pair.travel + (distance - reach), 0, 0.0f};
				remember(fresh, had);
				remember(fresh, kept);

				out.push_back(fresh);
			}
		}
	};

	if (own) {
		nodes_on(my_surface, b, mine, {}, my_surface, a, mine, {}, before_mine, old_on_mine,
		         pair.on_mine);

		if (pair.mine != pair.theirs)
			nodes_on(my_surface, a, mine, {}, my_surface, b, mine, {}, before_mine, old_on_mine,
			         pair.on_mine);
	} else {
		nodes_on(their_surface, b, theirs, shift, my_surface, a, mine, {}, before_mine, old_on_mine,
		         pair.on_mine);
		nodes_on(my_surface, a, mine, {}, their_surface, b, theirs, shift, before_theirs,
		         old_on_theirs, pair.on_theirs);
	}

	struct Line {
		int32_t index;

		int32_t a;
		int32_t b;

		float shortest;
		Box box;
	};

	const float near_by = radius + margin;

	const auto line_of = [near_by](const Surface &surface, const Lattice &lattice, Vec3 at,
	                               int32_t index, const Box &to, Line &line) {
		const Edge &edge = surface.edges[index];

		const Vec3 p = lattice.position[edge.a] + at;
		const Vec3 q = lattice.position[edge.b] + at;

		line = {index, edge.a, edge.b, INFINITY, {lowest_of(p, q), highest_of(p, q)}};

		if (!overlap(line.box.low, line.box.high, to.low, to.high, near_by))
			return false;

		for (int32_t k = edge.first; k < edge.first + edge.count; k++) {
			const Rim &rim = surface.rims[k];
			const Triangle &triangle = lattice.triangles[rim.triangle];

			if (!is_torn(triangle, lattice.beams))
				line.shortest = std::min(line.shortest, triangle.shortest);
		}

		return line.shortest < INFINITY;
	};

	std::vector<Line> lines;

	for (int32_t i = b.edges.first; i < b.edges.last; i++) {
		Line line;

		if (line_of(other, theirs, shift, i, a.now, line))
			lines.push_back(line);
	}

	for (int32_t i = a.edges.first; i < a.edges.last && !lines.empty(); i++) {
		Line edge;

		if (!line_of(my_surface, mine, {}, i, b.now, edge))
			continue;

		const Vec3 from = mine.position[edge.a];
		const Vec3 along = mine.position[edge.b] - from;

		for (const Line &next : lines) {
			if (own &&
			    ((pair.mine == pair.theirs && next.index <= edge.index) || edge.a == next.a ||
			     edge.a == next.b || edge.b == next.a || edge.b == next.b))
				continue;

			if (!overlap(edge.box.low, edge.box.high, next.box.low, next.box.high, near_by))
				continue;

			const float thickness = std::min(radius, 0.5f * std::min(edge.shortest, next.shortest));

			const Vec3 start = theirs.position[next.a] + shift;
			const Vec3 span = theirs.position[next.b] + shift - start;

			const float gap = line_gap(from, along, start, span);
			if (gap >= thickness + margin)
				continue;

			Cross fresh = {{edge.a, edge.b},
			               {next.a, next.b},
			               {edge.index, next.index},
			               thickness,
			               pair.travel + std::max(0.0f, gap - thickness),
			               0,
			               {}};

			for (const std::vector<Cross> *had : {&std::as_const(before), &old_crosses})
				for (const Cross &was : *had) {
					if (was.seen < tick - 1)
						continue;

					const bool same =
					    was.mine[0] == fresh.mine[0] && was.mine[1] == fresh.mine[1] &&
					    was.theirs[0] == fresh.theirs[0] && was.theirs[1] == fresh.theirs[1];
					const bool swapped =
					    own && was.mine[0] == fresh.theirs[0] && was.mine[1] == fresh.theirs[1] &&
					    was.theirs[0] == fresh.mine[0] && was.theirs[1] == fresh.mine[1];

					if (same || swapped) {
						fresh.seen = was.seen;
						fresh.side = same ? was.side : was.side * -1.0f;
					}
				}

			pair.crosses.push_back(fresh);
		}
	}
}

bool BodyContact::touch(Lattice &mine, Lattice &theirs, Vec3 shift, Cross &pair) const {
	pair.wake = INFINITY;

	const int32_t a = pair.mine[0];
	const int32_t b = pair.mine[1];

	const int32_t c = pair.theirs[0];
	const int32_t d = pair.theirs[1];

	const Vec3 from = mine.position[a];
	const Vec3 along = mine.position[b] - from;

	const Vec3 start = theirs.position[c] + shift;
	const Vec3 span = theirs.position[d] + shift - start;

	float s = 0.0f;
	float t = 0.0f;
	if (!closest_inside(from, along, start, span, s, t)) {
		pair.wake = std::max(0.0f, line_gap(from, along, start, span) - pair.thickness);
		pair.seen = 0;

		return false;
	}

	const Vec3 offset = from + along * s - (start + span * t);
	const float apart = length(offset);
	pair.wake = std::max(0.0f, apart - pair.thickness);

	const Vec3 relative = mine.velocity[a] * (1.0f - s) + mine.velocity[b] * s -
	                      (theirs.velocity[c] * (1.0f - t) + theirs.velocity[d] * t);

	if (apart >= pair.thickness + length(relative) * DT) {
		pair.seen = 0;

		return false;
	}

	if (!whole(my_surface, mine, pair.edge[0]) ||
	    !whole(own ? my_surface : their_surface, theirs, pair.edge[1])) {
		pair.wake = INFINITY;

		return false;
	}

	Vec3 normal;
	if (apart > MIN_LENGTH)
		normal = offset * (1.0f / apart);
	else {
		const Vec3 across = cross(along, span);
		normal = across * ((dot(across, relative) > 0.0f ? -1.0f : 1.0f) / length(across));
	}

	float distance = apart;
	if (pair.seen >= tick - 1 && dot(normal, pair.side) < 0.0f) {
		normal = normal * -1.0f;
		distance = -distance;
	}

	pair.side = normal;
	pair.seen = tick;

	float depth = pair.thickness - distance;
	if (depth > 0.0f)
		depth *= BODY_RECOVER;

	if (!(dot(relative, normal) < std::min(depth / DT, BODY_PUSH_SPEED)))
		return false;

	const bool my_wall = mine.fixed[a] && mine.fixed[b];
	const bool their_wall = theirs.fixed[c] && theirs.fixed[d];

	const float a_m = my_wall ? 0.0f : mine.inv_mass[a];
	const float b_m = my_wall ? 0.0f : mine.inv_mass[b];

	const float c_m = their_wall ? 0.0f : theirs.inv_mass[c];
	const float d_m = their_wall ? 0.0f : theirs.inv_mass[d];

	const float give =
	    (1.0f - s) * (1.0f - s) * a_m + s * s * b_m + (1.0f - t) * (1.0f - t) * c_m + t * t * d_m;
	if (give <= 0.0f)
		return false;

	const float rough = 0.5f * (mine.grip[a] * (1.0f - s) + mine.grip[b] * s +
	                            theirs.grip[c] * (1.0f - t) + theirs.grip[d] * t);

	Vec3 after = relative;
	contact(after, normal, depth, Grip{}.scaled(rough), BODY_PUSH_SPEED);

	const Vec3 impulse = (after - relative) * (1.0f / give);

	mine.velocity[a] = mine.velocity[a] + impulse * ((1.0f - s) * a_m);
	mine.velocity[b] = mine.velocity[b] + impulse * (s * b_m);

	theirs.velocity[c] = theirs.velocity[c] - impulse * ((1.0f - t) * c_m);
	theirs.velocity[d] = theirs.velocity[d] - impulse * (t * d_m);

	return true;
}