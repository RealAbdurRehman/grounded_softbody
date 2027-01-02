#include "core/lattice.h"

#include <algorithm>
#include <numeric>

namespace {
constexpr float RECENTRE_DISTANCE = 16.0f;
constexpr float SMALL_SIZE = 0.02f;
} // namespace

int Lattice::add_node(double x, double y, double z, float mass) {
	if (position.empty()) {
		origin[0] = std::round(x);
		origin[1] = std::round(y);
		origin[2] = std::round(z);
	}

	position.push_back(to_local(x, y, z));
	velocity.push_back({});
	shifted.push_back({});

	force.push_back({});
	inv_mass.push_back(1.0f / mass);
	grip.push_back(1.0f);
	skinned.push_back(0);

	surface.push_back(1.0f);
	volume.push_back(1.0f);

	fixed.push_back(0);
	no_ground.push_back(0);
	through_ground.push_back(0);

	return static_cast<int>(position.size()) - 1;
}

int Lattice::add_beam(int a, int b, float spring, float damp) {
	const float rest = length(position[b] - position[a]);
	beams.push_back({a, b, rest, spring, damp});
	beams.back().original = rest;

	return static_cast<int>(beams.size()) - 1;
}

int Lattice::add_triangle(int a, int b, int c) {
	Triangle triangle = {a, b, c};
	skinned[a] = skinned[b] = skinned[c] = 1;

	const int ends[3][2] = {{a, b}, {b, c}, {c, a}};
	for (int side = 0; side < 3; side++) {
		for (size_t i = 0; i < beams.size(); i++) {
			const Beam &beam = beams[i];
			if ((beam.a == ends[side][0] && beam.b == ends[side][1]) ||
			    (beam.a == ends[side][1] && beam.b == ends[side][0])) {
				triangle.edges[side] = static_cast<int32_t>(i);

				break;
			}
		}
	}

	triangle.shortest =
	    std::min({length(position[b] - position[a]), length(position[c] - position[b]),
		          length(position[a] - position[c])});

	triangles.push_back(triangle);

	return static_cast<int>(triangles.size()) - 1;
}

void Lattice::find_pieces() {
	const int32_t count = static_cast<int32_t>(position.size());

	size_t changes = beams.size();
	for (const Beam &beam : beams)
		changes += beam.broken;

	if (changes == seen_changes && piece_of.size() == position.size())
		return;

	seen_changes = changes;

	std::vector<int32_t> root(count);
	std::iota(root.begin(), root.end(), 0);

	const auto find = [&](int32_t i) {
		while (root[i] != i)
			i = root[i] = root[root[i]];

		return i;
	};

	for (const Beam &beam : beams)
		if (!beam.broken)
			root[find(beam.a)] = find(beam.b);

	std::vector<int32_t> number(count, -1);
	std::vector<int32_t> found(count);

	int32_t total = 0;

	for (int32_t i = 0; i < count; i++) {
		int32_t &own = number[find(i)];
		if (own < 0)
			own = total++;

		found[i] = own;
	}

	if (found == piece_of)
		return;

	piece_of.swap(found);
	pieces.assign(total, {});

	for (int32_t i = 0; i < count; i++) {
		Piece &piece = pieces[piece_of[i]];

		piece.size++;
		piece.mass += 1.0f / inv_mass[i];
	}

	std::vector<int32_t> next(total);
	for (int32_t k = 1; k < total; k++)
		next[k] = pieces[k].first = pieces[k - 1].first + pieces[k - 1].size;

	piece_nodes.resize(count);
	for (int32_t i = 0; i < count; i++)
		piece_nodes[next[piece_of[i]]++] = i;

	// A broken off part of only these lands again
	std::vector<uint8_t> grounded(total, 0);
	for (int32_t i = 0; i < count; i++)
		if (!no_ground[i])
			grounded[piece_of[i]] = 1;

	for (int32_t i = 0; i < count; i++)
		through_ground[i] = no_ground[i] && grounded[piece_of[i]];
}

Solid Lattice::solid_of(const int32_t *nodes, int count) const {
	Solid solid;

	for (int k = 0; k < count; k++) {
		const int32_t i = nodes[k];
		const float own = 1.0f / inv_mass[i];

		solid.mass += own;
		solid.centre = solid.centre + position[i] * own;
		solid.drift = solid.drift + velocity[i] * own;
	}

	solid.centre = solid.centre * (1.0f / solid.mass);
	solid.drift = solid.drift * (1.0f / solid.mass);

	const float least = solid.mass * SMALL_SIZE * SMALL_SIZE;

	Vec3 x = {least, 0.0f, 0.0f};
	Vec3 y = {0.0f, least, 0.0f};
	Vec3 z = {0.0f, 0.0f, least};

	Vec3 swing;

	for (int k = 0; k < count; k++) {
		const int32_t i = nodes[k];
		const float own = 1.0f / inv_mass[i];

		const Vec3 out = position[i] - solid.centre;
		const float far = dot(out, out);

		x = x + (Vec3{far, 0.0f, 0.0f} - out * out.x) * own;
		y = y + (Vec3{0.0f, far, 0.0f} - out * out.y) * own;
		z = z + (Vec3{0.0f, 0.0f, far} - out * out.z) * own;

		swing = swing + cross(out, velocity[i] - solid.drift) * own;
		solid.moving += dot(velocity[i], velocity[i]) * own;
	}

	const float flip = 1.0f / dot(x, cross(y, z));

	solid.turn_x = cross(y, z) * flip;
	solid.turn_y = cross(z, x) * flip;
	solid.turn_z = cross(x, y) * flip;

	solid.spin = solid.turn_x * swing.x + solid.turn_y * swing.y + solid.turn_z * swing.z;
	solid.turning = dot(solid.spin, swing);

	return solid;
}

Vec3 Lattice::to_local(double x, double y, double z) const {
	return {static_cast<float>(x - origin[0]), static_cast<float>(y - origin[1]),
	        static_cast<float>(z - origin[2])};
}

void Lattice::recentre() {
	if (pieces.empty())
		return;

	// Follows the biggest piece
	const auto smaller = [](const Piece &a, const Piece &b) { return a.size < b.size; };
	const Piece &largest = *std::max_element(pieces.begin(), pieces.end(), smaller);

	Vec3 middle;
	for (int32_t k = largest.first; k < largest.first + largest.size; k++)
		middle = middle + position[piece_nodes[k]];

	middle = middle * (1.0f / largest.size);

	if (std::fabs(middle.x) < RECENTRE_DISTANCE && std::fabs(middle.y) < RECENTRE_DISTANCE &&
	    std::fabs(middle.z) < RECENTRE_DISTANCE)
		return;

	const Vec3 shift = {std::round(middle.x), std::round(middle.y), std::round(middle.z)};
	origin[0] += shift.x;
	origin[1] += shift.y;
	origin[2] += shift.z;

	for (Vec3 &p : position)
		p = p - shift;

	for (Piece &piece : pieces)
		piece.centre = piece.centre - shift;
}

void Lattice::list_ends() {
	if (ends.size() == beams.size() * 2 && first_end.size() == position.size() + 1)
		return;

	first_end.assign(position.size() + 1, 0);
	for (const Beam &beam : beams) {
		first_end[beam.a + 1]++;
		first_end[beam.b + 1]++;
	}

	for (size_t i = 1; i < first_end.size(); i++)
		first_end[i] += first_end[i - 1];

	std::vector<int32_t> next = first_end;

	ends.resize(beams.size() * 2);
	for (size_t i = 0; i < beams.size(); i++) {
		const int32_t end = static_cast<int32_t>(i) * 2;

		ends[next[beams[i].a]++] = end;
		ends[next[beams[i].b]++] = end + 1;
	}
}
