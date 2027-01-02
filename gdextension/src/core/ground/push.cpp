#include "core/ground/soft_ground.h"
#include "core/ground/sunk.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float CLOSED = 0.001f;

bool over(const Colliders::Near &patch, Vec3 p) {
	const Vec3 out = p - patch.centre;

	return std::fabs(dot(out, patch.shape->axis_x)) <= patch.shape->half.x &&
	       std::fabs(dot(out, patch.shape->axis_z)) <= patch.shape->half.z;
}

float under(const Colliders::Near &patch, Vec3 p) {
	return patch.shape->half.y - dot(p - patch.centre, patch.shape->axis_y);
}
} // namespace

void SoftGround::push(Lattice &lattice, const Colliders &colliders) {
	const std::vector<Colliders::Near> &patches = colliders.soft_nearby();

	busy = false;
	if (patches.empty())
		return;

	find_nodes(lattice, patches, colliders.radius);
	if (!busy)
		return;

	find_pieces(lattice);

	push_skin(lattice, colliders.radius);
	push_loose(lattice, colliders.radius);

	hold_up(lattice);
}

void SoftGround::find_nodes(const Lattice &lattice, const std::vector<Colliders::Near> &patches,
                            float radius) {
	nodes.assign(lattice.position.size(), {});

	for (size_t i = 0; i < nodes.size(); i++) {
		const Vec3 p = lattice.position[i];

		for (const Colliders::Near &patch : patches) {
			// Water still counts, mud and sand don't
			if (lattice.through_ground[i] && !patch.shape->soft.liquid())
				continue;

			const float depth = under(patch, p);

			if (depth + radius > 0.0f && depth - radius < 2.0f * patch.shape->half.y &&
			    over(patch, p)) {
				nodes[i].patch = &patch;
				nodes[i].depth = depth + radius;

				busy = true;
				break;
			}
		}
	}
}

int32_t SoftGround::piece_of(int32_t node) {
	while (joined[node] != node) {
		joined[node] = joined[joined[node]];
		node = joined[node];
	}

	return node;
}

void SoftGround::find_pieces(const Lattice &lattice) {
	joined.resize(nodes.size());
	for (size_t i = 0; i < joined.size(); i++)
		joined[i] = static_cast<int32_t>(i);

	for (const Triangle &triangle : lattice.triangles) {
		if (is_torn(triangle, lattice.beams))
			continue;

		const int32_t first = piece_of(triangle.a);
		joined[piece_of(triangle.b)] = first;
		joined[piece_of(triangle.c)] = first;
	}

	pieces.assign(nodes.size(), {});
	wetted.assign(lattice.triangles.size(), {});

	for (size_t t = 0; t < lattice.triangles.size(); t++) {
		const Triangle &triangle = lattice.triangles[t];
		if (is_torn(triangle, lattice.beams))
			continue;

		const Vec3 a = lattice.position[triangle.a];
		const Vec3 face =
		    cross(lattice.position[triangle.b] - a, lattice.position[triangle.c] - a) * 0.5f;

		wetted[t].face = face;

		Piece &piece = pieces[piece_of(triangle.a)];
		piece.face = piece.face + face;
		piece.area += length(face);

		const int32_t ids[3] = {triangle.a, triangle.b, triangle.c};
		for (const int32_t id : ids) {
			const Colliders::Near *patch = nodes[id].patch;
			piece.shallowest =
			    std::min(piece.shallowest,
				         patch ? std::max(0.0f, under(*patch, lattice.position[id])) : 0.0f);

			if (patch)
				continue;

			for (const int32_t other : ids)
				if (nodes[other].patch && under(*nodes[other].patch, lattice.position[id]) > 0.0f)
					piece.spills = true;
		}
	}
}

void SoftGround::push_skin(Lattice &lattice, float radius) {
	for (size_t t = 0; t < lattice.triangles.size(); t++) {
		const Triangle &triangle = lattice.triangles[t];
		const int32_t ids[3] = {triangle.a, triangle.b, triangle.c};
		Wetted &skin = wetted[t];

		const Colliders::Near *patch = nullptr;
		for (const int32_t id : ids)
			if (nodes[id].patch)
				patch = nodes[id].patch;

		if (!patch || is_torn(triangle, lattice.beams))
			continue;

		const Soft &soft = patch->shape->soft;
		const float thickness = soft.liquid() ? 0.0f : radius;

		float depth[3];
		for (int i = 0; i < 3; i++) {
			const Vec3 p = lattice.position[ids[i]];
			depth[i] = over(*patch, p) ? under(*patch, p) + thickness : 0.0f;
		}

		const Sunk sunk = sunk_part(depth);
		if (total(sunk.area) <= 0.0f)
			continue;

		skin.sunk = sunk.area;

		const float size = length(skin.face);
		const float share[3] = {sunk.area.x, sunk.area.y, sunk.area.z};

		for (int i = 0; i < 3; i++) {
			if (!soft.liquid() && lattice.through_ground[ids[i]])
				continue;

			Node &node = nodes[ids[i]];
			if (!node.patch)
				node.patch = patch;

			node.wet += size * share[i] * lattice.surface[ids[i]];
		}

		if (soft.liquid()) {
			const Piece &piece = pieces[piece_of(triangle.a)];
			const Vec3 pressure = sunk.pressure - sunk.area * piece.shallowest;

			const bool closed = !piece.spills && length(piece.face) < CLOSED * piece.area;
			const float corner[3] = {pressure.x, pressure.y, pressure.z};

			for (int i = 0; i < 3; i++) {
				Vec3 lift = skin.face * (-soft.density * GRAVITY * corner[i]);
				if (!closed)
					lift.x = lift.z = 0.0f;

				lift.y *= lattice.volume[ids[i]];
				lattice.force[ids[i]] = lattice.force[ids[i]] + lift;
			}
		} else {
			const float footprint = std::max(0.0f, -dot(skin.face, patch->shape->axis_y));
			const float weight = soft.density * GRAVITY * footprint;
			const float corner[3] = {sunk.pressure.x, sunk.pressure.y, sunk.pressure.z};

			for (int i = 0; i < 3; i++)
				nodes[ids[i]].lift += weight * corner[i] * lattice.volume[ids[i]];
		}
	}
}

void SoftGround::push_loose(Lattice &lattice, float radius) {
	const float circle = 0.5f * TAU * radius * radius;

	for (size_t i = 0; i < nodes.size(); i++) {
		Node &node = nodes[i];
		if (!node.patch || lattice.skinned[i])
			continue;

		const Soft &soft = node.patch->shape->soft;
		node.wet = circle * lattice.surface[i];

		if (!lattice.triangles.empty())
			continue;

		if (soft.liquid()) {
			const float height = std::min(std::max(node.depth, 0.0f), 2.0f * radius);
			const float ball = TAU * height * height * (3.0f * radius - height) / 6.0f;

			lattice.force[i].y += soft.density * GRAVITY * ball * lattice.volume[i];
		} else
			node.lift = soft.density * GRAVITY * node.depth * circle * lattice.volume[i];
	}
}

void SoftGround::hold_up(Lattice &lattice) {
	for (size_t i = 0; i < nodes.size(); i++) {
		Node &node = nodes[i];
		if (!node.patch || node.lift <= 0.0f)
			continue;

		const Vec3 up = node.patch->shape->axis_y;

		if (!node.patch->shape->soft.liquid()) {
			const float weight = GRAVITY / lattice.inv_mass[i] * up.y - dot(lattice.force[i], up);
			const float stops = weight - dot(lattice.velocity[i], up) / (DT * lattice.inv_mass[i]);

			node.lift = std::min(node.lift, std::max(0.0f, stops));
		}

		lattice.force[i] = lattice.force[i] + up * node.lift;
	}
}
