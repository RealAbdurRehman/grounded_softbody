#include "core/forces/beams.h"

#include "core/common/constants.h"
#include "core/common/workers.h"
#include "core/damage/plasticity.h"

#include <algorithm>

namespace {
constexpr size_t SPLIT_BEAMS = 1000; // Smaller bodies aren't worth splitting
constexpr int PARTS = 12;

template <typename Give>
// Works out each beam's pull
void stretch(Lattice &lattice, size_t from, size_t to, bool can_snap, const Give &give) {
	for (size_t i = from; i < to; i++) {
		Beam &beam = lattice.beams[i];

		if (beam.broken)
			continue;

		const Vec3 axis = lattice.position[beam.b] - lattice.position[beam.a];
		const float current = length(axis);

		if (current < MIN_LENGTH)
			continue;

		const bool one_sided = beam.type != BEAM_NORMAL;
		if (one_sided && is_slack(beam, current)) {
			if (can_snap && beam.type == BEAM_SUPPORT &&
			    current > beam.original * (1.0f + beam.reach))
				beam.broken = true;

			beam.damp_speed = 0.0f;

			continue;
		}

		const Vec3 normal = axis * (1.0f / current);
		const float rate = dot(lattice.velocity[beam.b] - lattice.velocity[beam.a], normal);

		apply_yield(beam, current);

		float tension = beam.spring * (current - beam.rest) + beam.damp * damping_speed(beam, rate);
		if (one_sided)
			tension = one_way(beam.type, tension);

		const bool crushed = beam.rest < beam.original * SQUASH_SNAP_SHARE;
		const bool pulled = std::fabs(beam.spring * (current - beam.rest)) > beam.strength;

		if (can_snap && (crushed || pulled)) {
			const bool squashed = beam.type == BEAM_NORMAL && current < beam.rest;

			if (squashed ? crushed : pulled) {
				beam.broken = true;

				continue;
			}
		}

		if (std::fabs(tension) > std::fabs(beam.peak))
			beam.peak = tension;

		give(i, beam, normal * tension);
	}
}

// Lists which beams touch each node
void list_ends(Lattice &lattice) {
	std::vector<int32_t> &first = lattice.first_end;

	first.assign(lattice.position.size() + 1, 0);
	for (const Beam &beam : lattice.beams) {
		first[beam.a + 1]++;
		first[beam.b + 1]++;
	}

	for (size_t i = 1; i < first.size(); i++)
		first[i] += first[i - 1];

	std::vector<int32_t> next = first;

	lattice.ends.resize(lattice.beams.size() * 2);
	for (size_t i = 0; i < lattice.beams.size(); i++) {
		const int32_t end = static_cast<int32_t>(i) * 2;

		lattice.ends[next[lattice.beams[i].a]++] = end;
		lattice.ends[next[lattice.beams[i].b]++] = end + 1;
	}
}

// Adds a node's pulls in beam in order
void add_pulls(Lattice &lattice, size_t node) {
	Vec3 force = lattice.force[node];

	for (int32_t i = lattice.first_end[node]; i < lattice.first_end[node + 1]; i++) {
		const int32_t end = lattice.ends[i];
		const float sign = end % 2 == 0 ? 1.0f : -1.0f;

		force = force + lattice.pulls[end / 2] * sign;
	}

	lattice.force[node] = force;
}

// Shares one body between cores
void split_beam_forces(Lattice &lattice, bool can_snap) {
	const size_t beams = lattice.beams.size();
	const size_t nodes = lattice.position.size();

	if (lattice.ends.size() != beams * 2 || lattice.first_end.size() != nodes + 1)
		list_ends(lattice);

	lattice.pulls.resize(beams);

	workers.run(PARTS, [&](int part) {
		const size_t from = beams * part / PARTS;
		const size_t to = beams * (part + 1) / PARTS;

		std::fill(lattice.pulls.begin() + from, lattice.pulls.begin() + to, Vec3{});

		stretch(lattice, from, to, can_snap,
		        [&](size_t i, const Beam &, Vec3 pull) { lattice.pulls[i] = pull; });
	});

	workers.run(PARTS, [&](int part) {
		for (size_t i = nodes * part / PARTS; i < nodes * (part + 1) / PARTS; i++)
			add_pulls(lattice, i);
	});
}
} // namespace

bool worth_splitting(const Lattice &lattice) {
	return lattice.beams.size() >= SPLIT_BEAMS;
}

void apply_beam_forces(Lattice &lattice, bool can_snap) {
	if (worth_splitting(lattice) && workers.idle()) {
		split_beam_forces(lattice, can_snap);
		return;
	}

	stretch(lattice, 0, lattice.beams.size(), can_snap, [&](size_t, const Beam &beam, Vec3 pull) {
		lattice.force[beam.a] = lattice.force[beam.a] + pull;
		lattice.force[beam.b] = lattice.force[beam.b] - pull;
	});
}

void fade_peaks(Lattice &lattice, float keep) {
	for (Beam &beam : lattice.beams)
		beam.peak *= keep;
}