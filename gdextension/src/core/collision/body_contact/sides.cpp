#include "core/collision/body_contact/sides.h"

#include <cmath>

namespace {
constexpr int OWN_VOTES = 3; // How much a node's own side counts

constexpr float OFF_LEVEL = 0.5f;  // How far a neighbor must stick out to count
constexpr float BENT_SHARE = 0.2f; // Stretch that marks a node as bent

template <class Job> void each_joined(const Lattice &lattice, int32_t node, Job job) {
	for (int32_t i = lattice.first_end[node]; i < lattice.first_end[node + 1]; i++) {
		const int32_t end = lattice.ends[i];
		const Beam &beam = lattice.beams[end / 2];

		if (!beam.broken)
			job(end % 2 == 0 ? beam.b : beam.a, beam);
	}
}

bool bent(const Lattice &lattice, int32_t node) {
	bool found = false;

	each_joined(lattice, node, [&](int32_t other, const Beam &beam) {
		const float now = length(lattice.position[other] - lattice.position[node]);

		if (beam.type == BEAM_NORMAL && std::fabs(now - beam.original) > BENT_SHARE * beam.original)
			found = true;
	});

	return found;
}

int lean(Vec3 joined, Vec3 node, Vec3 point, Vec3 normal) {
	const Vec3 step = joined - node;

	if (std::fabs(dot(step, normal)) <= OFF_LEVEL * length(step))
		return 0;

	return dot(joined - point, normal) >= 0.0f ? 1 : -1;
}
} // namespace

float node_side(const Lattice &nodes, int32_t node, Vec3 shift, Vec3 corner, Vec3 face,
                float side) {
	if (bent(nodes, node))
		return side;

	int joined = 0;
	int votes = 0;

	each_joined(nodes, node, [&](int32_t other, const Beam &) {
		votes += lean(nodes.position[other], nodes.position[node], corner - shift, face);
		joined++;
	});

	if (joined <= OWN_VOTES)
		return side;

	return OWN_VOTES * side + votes < 0.0f ? -1.0f : 1.0f;
}

bool edges_crossed(const Lattice &mine, const Lattice &theirs, Vec3 shift, const int32_t *a,
                   const int32_t *b, Vec3 p, Vec3 q, Vec3 normal) {
	if (bent(mine, a[0]) || bent(mine, a[1]) || bent(theirs, b[0]) || bent(theirs, b[1]))
		return false;

	int joined = 0;

	int my_votes = 0;
	int their_votes = 0;

	for (int end = 0; end < 2; end++) {
		each_joined(mine, a[end], [&](int32_t other, const Beam &) {
			if (other == a[0] || other == a[1])
				return;

			my_votes += lean(mine.position[other], mine.position[a[end]], q, normal);
			joined++;
		});

		each_joined(theirs, b[end], [&](int32_t other, const Beam &) {
			if (other == b[0] || other == b[1])
				return;

			their_votes -= lean(theirs.position[other], theirs.position[b[end]], p - shift, normal);
			joined++;
		});
	}

	if (my_votes > 0 || their_votes > 0 || joined <= OWN_VOTES)
		return false;

	return OWN_VOTES + my_votes + their_votes < 0;
}
