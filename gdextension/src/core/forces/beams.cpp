#include "core/forces/beams.h"

#include "core/common/constants.h"
#include "core/common/workers.h"
#include "core/damage/plasticity.h"

#include <algorithm>
#include <cstdlib>

namespace {
constexpr size_t SPLIT_BEAMS = 1000; // Smaller bodies aren't worth splitting
constexpr int PARTS = 12;

constexpr float SLACK_DAMPING = 0.1f;
constexpr int OUTER_BEAMS = 2; // Beams an outside node never loses

// A beam pulled past its strength
struct Overload {
	size_t beam;
	Vec3 pull;

	bool snapped = false; // A support that already snapped
};

template <typename Give>
// Works out each beam's pull
void stretch(Lattice &lattice, size_t from, size_t to, bool can_snap,
             std::vector<Overload> &overloads, const Give &give) {
	for (size_t i = from; i < to; i++) {
		Beam &beam = lattice.beams[i];

		if (beam.broken)
			continue;

		const Vec3 axis = lattice.position[beam.b] - lattice.position[beam.a];
		const float current = length(axis);

		if (current < MIN_LENGTH)
			continue;

		const bool one_sided = beam.type != BEAM_NORMAL;
		const bool slack = one_sided && is_slack(beam, current);

		// A support stretched too far snaps
		if (slack && can_snap && beam.type == BEAM_SUPPORT &&
		    current > beam.rest * (1.0f + beam.reach)) {
			beam.broken = true;
			if (beam.break_group > 0)
				overloads.push_back({i, {}, true});

			continue;
		}

		const Vec3 normal = axis * (1.0f / current);
		const float rate = dot(lattice.velocity[beam.b] - lattice.velocity[beam.a], normal);

		const float damping = beam.damp * damping_speed(beam, rate);

		float tension = beam.spring * (current - beam.rest) + damping;
		if (one_sided)
			tension = slack ? SLACK_DAMPING * damping : one_way(beam.type, tension);

		// Past a limit the beam bends or breaks
		if (std::fabs(tension) > std::min({beam.squash_limit, beam.stretch_limit, beam.strength})) {
			if (!slack)
				tension = apply_yield(beam, current, tension);

			if (can_snap && std::fabs(tension) > beam.strength) {
				beam.peak = tension;
				overloads.push_back({i, normal * tension});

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
	if (lattice.ends.size() == lattice.beams.size() * 2 &&
	    lattice.first_end.size() == lattice.position.size() + 1)
		return;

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

// Adds a node's pulls in beam order
void add_pulls(Lattice &lattice, size_t node) {
	Vec3 force = lattice.force[node];

	for (int32_t i = lattice.first_end[node]; i < lattice.first_end[node + 1]; i++) {
		const int32_t end = lattice.ends[i];
		const float sign = end % 2 == 0 ? 1.0f : -1.0f;

		force = force + lattice.pulls[end / 2] * sign;
	}

	lattice.force[node] = force;
}

// Is a node down to its last beams
bool must_hold(const Lattice &lattice, int32_t node) {
	if (!lattice.skinned[node])
		return false;

	int left = 0;
	for (int32_t i = lattice.first_end[node]; i < lattice.first_end[node + 1]; i++) {
		const Beam &beam = lattice.beams[lattice.ends[i] / 2];

		left += !beam.broken && beam.type == BEAM_NORMAL;
	}

	return left <= OUTER_BEAMS;
}

// Breaks every beam in a group
void snap_group(Lattice &lattice, int32_t group) {
	for (Beam &beam : lattice.beams)
		if (std::abs(beam.break_group) == group)
			beam.broken = true;
}

// Breaks beams one at a time, in order
void break_overloads(Lattice &lattice, const std::vector<Overload> &overloads) {
	if (overloads.empty())
		return;

	list_ends(lattice);

	for (const Overload &overload : overloads) {
		Beam &beam = lattice.beams[overload.beam];

		// Hold it or break it
		if (!overload.snapped) {
			if (beam.broken)
				continue;

			if (must_hold(lattice, beam.a) || must_hold(lattice, beam.b)) {
				beam.strength = 2.0f * std::min(beam.squash_limit, beam.stretch_limit);

				lattice.force[beam.a] = lattice.force[beam.a] + overload.pull;
				lattice.force[beam.b] = lattice.force[beam.b] - overload.pull;

				continue;
			}

			beam.broken = true;
		}

		if (beam.break_group > 0)
			snap_group(lattice, beam.break_group);
	}
}

// Shares one body between cores
void split_beam_forces(Lattice &lattice, bool can_snap) {
	const size_t beams = lattice.beams.size();
	const size_t nodes = lattice.position.size();

	list_ends(lattice);

	lattice.pulls.resize(beams);
	std::vector<Overload> overloads[PARTS];

	workers.run(PARTS, [&](int part) {
		const size_t from = beams * part / PARTS;
		const size_t to = beams * (part + 1) / PARTS;

		std::fill(lattice.pulls.begin() + from, lattice.pulls.begin() + to, Vec3{});

		stretch(lattice, from, to, can_snap, overloads[part],
		        [&](size_t i, const Beam &, Vec3 pull) { lattice.pulls[i] = pull; });
	});

	workers.run(PARTS, [&](int part) {
		for (size_t i = nodes * part / PARTS; i < nodes * (part + 1) / PARTS; i++)
			add_pulls(lattice, i);
	});

	for (const std::vector<Overload> &part : overloads)
		break_overloads(lattice, part);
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

	std::vector<Overload> overloads;

	stretch(lattice, 0, lattice.beams.size(), can_snap, overloads,
	        [&](size_t, const Beam &beam, Vec3 pull) {
		        lattice.force[beam.a] = lattice.force[beam.a] + pull;
		        lattice.force[beam.b] = lattice.force[beam.b] - pull;
	        });

	break_overloads(lattice, overloads);
}

void fade_peaks(Lattice &lattice, float keep) {
	for (Beam &beam : lattice.beams)
		beam.peak *= keep;
}