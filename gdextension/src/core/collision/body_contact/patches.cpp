#include "core/collision/body_contact/patches.h"

#include "core/common/constants.h"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace {
constexpr int PATCH = 16;

struct Item {
	int32_t piece;
	int32_t index;

	Vec3 middle;
};

// Halves a group until it is small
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

std::vector<size_t> split_pieces(std::vector<Item> &items) {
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

bool Patches::stale(const Lattice &lattice) const {
	return triangles != lattice.triangles.size() || last.size() != lattice.position.size() ||
	       pieces != lattice.pieces.size();
}

void Patches::cut(const Lattice &lattice) {
	const int32_t count = static_cast<int32_t>(lattice.position.size());

	const auto piece_of = [&](int32_t node) {
		return lattice.piece_of.size() == lattice.position.size() ? lattice.piece_of[node] : 0;
	};

	*this = Patches{};
	triangles = lattice.triangles.size();
	pieces = lattice.pieces.size();

	last = lattice.position;

	moved.resize(count);
	coming.resize(count);
	std::copy(lattice.origin, lattice.origin + 3, origin);

	std::vector<Item> items;

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		const Triangle &triangle = lattice.triangles[i];

		if (is_torn(triangle, lattice.beams))
			continue;

		const Vec3 sum = lattice.position[triangle.a] + lattice.position[triangle.b] +
		                 lattice.position[triangle.c];

		items.push_back({piece_of(triangle.a), static_cast<int32_t>(i), sum * (1.0f / 3.0f)});
	}

	std::vector<std::vector<int32_t>> patch_faces;
	std::vector<std::vector<int32_t>> patch_nodes;
	std::vector<std::vector<int32_t>> patch_tested;

	std::vector<int32_t> face_patch(lattice.triangles.size(), -1);
	std::vector<uint8_t> taken(count, 0);

	std::vector<int32_t> piece;
	std::vector<Vec3> middle;

	size_t first = 0;
	for (const size_t end : split_pieces(items)) {
		patch_faces.emplace_back();
		patch_nodes.emplace_back();
		patch_tested.emplace_back();

		piece.push_back(items[first].piece);

		Vec3 sum;

		for (size_t i = first; i < end; i++) {
			const int32_t index = items[i].index;
			const Triangle &triangle = lattice.triangles[index];

			patch_faces.back().push_back(index);
			face_patch[index] = static_cast<int32_t>(patch_faces.size()) - 1;
			sum = sum + items[i].middle;

			for (const int32_t node : {triangle.a, triangle.b, triangle.c})
				patch_nodes.back().push_back(node);
		}

		middle.push_back(sum * (1.0f / (end - first)));
		first = end;

		std::sort(patch_faces.back().begin(), patch_faces.back().end());

		std::vector<int32_t> &ids = patch_nodes.back();
		std::sort(ids.begin(), ids.end());

		ids.erase(std::unique(ids.begin(), ids.end()), ids.end());

		for (const int32_t node : ids)
			if (!taken[node]) {
				taken[node] = 1;
				patch_tested.back().push_back(node);
			}
	}

	const size_t skinned = patch_faces.size();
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

		patch_nodes[nearest].push_back(node);
		patch_tested[nearest].push_back(node);
	}

	first = 0;
	for (const size_t end : split_pieces(loose)) {
		patch_faces.emplace_back();
		patch_nodes.emplace_back();

		for (size_t i = first; i < end; i++)
			patch_nodes.back().push_back(loose[i].index);

		patch_tested.push_back(patch_nodes.back());
		first = end;
	}

	for (size_t i = 0; i < lattice.triangles.size(); i++) {
		if (face_patch[i] < 0)
			continue;

		const Triangle &triangle = lattice.triangles[i];
		const int32_t around[3] = {triangle.a, triangle.b, triangle.c};

		for (int side = 0; side < 3; side++) {
			const int32_t one = around[side];
			const int32_t two = around[(side + 1) % 3];

			rims.push_back({std::min(one, two), std::max(one, two), static_cast<int32_t>(i), side});
		}
	}

	std::sort(rims.begin(), rims.end(), [](const Rim &x, const Rim &y) {
		return std::tie(x.a, x.b, x.triangle, x.side) < std::tie(y.a, y.b, y.triangle, y.side);
	});

	std::vector<std::vector<Edge>> patch_edges(patch_faces.size());

	const int32_t total = static_cast<int32_t>(rims.size());
	for (int32_t begin = 0, end = 0; begin < total; begin = end) {
		const Rim &rim = rims[begin];

		while (end < total && rims[end].a == rim.a && rims[end].b == rim.b)
			end++;

		patch_edges[face_patch[rim.triangle]].push_back({rim.a, rim.b, begin, end - begin});
	}

	const auto add = [](auto &list, const auto &some) {
		const int32_t from = static_cast<int32_t>(list.size());
		list.insert(list.end(), some.begin(), some.end());

		return Span{from, static_cast<int32_t>(list.size())};
	};

	all.resize(patch_faces.size());

	for (size_t i = 0; i < patch_faces.size(); i++) {
		Patch &patch = all[i];

		patch.nodes = add(nodes, patch_nodes[i]);
		patch.tested = add(tested, patch_tested[i]);
		patch.faces = add(faces, patch_faces[i]);
		patch.edges = add(edges, patch_edges[i]);

		patch.room = {{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};

		for (const int32_t node : patch_nodes[i]) {
			patch.next_middle = patch.next_middle + lattice.position[node];
			patch.next_coming = patch.next_coming + lattice.velocity[node] * DT;
		}

		patch.next_middle = patch.next_middle * (1.0f / patch_nodes[i].size());
		patch.next_coming = patch.next_coming * (1.0f / patch_nodes[i].size());
	}
}

bool Patches::follow(const Lattice &lattice, Vec3 shift, Vec3 turn, Vec3 wound, float stretch) {
	const Vec3 jumped = {static_cast<float>(lattice.origin[0] - origin[0]),
	                     static_cast<float>(lattice.origin[1] - origin[1]),
	                     static_cast<float>(lattice.origin[2] - origin[2])};

	const bool recentred = length(jumped) > 0.0f || length(shift - slid) > 0.0f;

	std::copy(lattice.origin, lattice.origin + 3, origin);

	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		const Vec3 p = lattice.position[i];

		moved[i] = p - (last[i] - jumped);
		coming[i] = lattice.velocity[i] * DT;
		last[i] = p;
	}

	bool outgrown = false;

	const Vec3 slide = shift - slid;
	slid = shift;

	Vec3 total;
	for (const Vec3 &p : lattice.position)
		total = total + p;

	centre = total * (1.0f / count);

	Vec3 lowest = {INFINITY, INFINITY, INFINITY};
	Vec3 highest = lowest * -1.0f;

	for (Patch &patch : all) {
		patch.middle = patch.next_middle + slide - jumped;
		patch.moved = patch.next_moved * stretch;
		patch.coming = patch.next_coming;

		Vec3 moved_sum;
		Vec3 coming_sum;
		Vec3 sum;

		Vec3 low = {INFINITY, INFINITY, INFINITY};
		Vec3 high = low * -1.0f;

		float moved_most = 0.0f;
		float coming_most = 0.0f;

		for (int32_t k = patch.nodes.first; k < patch.nodes.last; k++) {
			const int32_t i = nodes[k];

			const Vec3 p = lattice.position[i] + shift;
			const Vec3 soon = p + coming[i];

			moved_sum = moved_sum + moved[i];
			coming_sum = coming_sum + coming[i];
			sum = sum + p;

			low = lowest_of(low, lowest_of(p, soon));
			high = highest_of(high, highest_of(p, soon));

			const Vec3 out = p - patch.middle;

			const Vec3 past = moved[i] - patch.moved - cross(wound, out);
			const Vec3 ahead = coming[i] - patch.coming - cross(turn, out);

			moved_most = std::max(moved_most, dot(past, past));
			coming_most = std::max(coming_most, dot(ahead, ahead));
		}

		const float share = 1.0f / (patch.nodes.last - patch.nodes.first);

		patch.next_moved = moved_sum * share;
		patch.next_coming = coming_sum * share;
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

	span = length(highest - lowest);

	return outgrown || recentred;
}

bool Patches::drift(const Lattice &lattice, Vec3 since, Vec3 turn, Motion &found) const {
	if (!std::equal(lattice.origin, lattice.origin + 3, origin))
		return false;

	Vec3 total;
	Vec3 speed;

	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		total = total + (lattice.position[i] - last[i]);
		speed = speed + lattice.velocity[i];
	}

	found.moved = total * (1.0f / count);
	found.coming = speed * (DT / count);

	float moved_most = 0.0f;
	float coming_most = 0.0f;

	for (size_t i = 0; i < count; i++) {
		const Vec3 out = lattice.position[i] - centre;

		const Vec3 past = lattice.position[i] - last[i] - found.moved - cross(since, out);
		const Vec3 ahead = lattice.velocity[i] * DT - found.coming - cross(turn, out);

		moved_most = std::max(moved_most, dot(past, past));
		coming_most = std::max(coming_most, dot(ahead, ahead));
	}

	found.spread = std::sqrt(moved_most) + std::sqrt(coming_most);

	return true;
}

bool Patches::whole(const Lattice &lattice, int32_t edge) const {
	const Edge &found = edges[edge];

	for (int32_t k = found.first; k < found.first + found.count; k++)
		if (!is_torn(lattice.triangles[rims[k].triangle], lattice.beams))
			return true;

	return false;
}
