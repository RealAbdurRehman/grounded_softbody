#include "core/forces/beams.h"

#include "core/damage/plasticity.h"

#include "core/common/constants.h"
#include "core/common/float4.h"
#include "core/common/workers.h"

#include <algorithm>
#include <cstddef>
#include <cstdlib>

namespace {
constexpr size_t LANES = 4;          // Beams done together
constexpr size_t SPLIT_BEAMS = 1000; // Smaller bodies aren't worth splitting

constexpr int PARTS = 12;

constexpr float SLACK_DAMPING = 0.1f;

// A beam pulled past its strength
struct Overload {
	size_t beam;

	bool snapped = false; // A support that already snapped
};

inline Float4 packed(Vec3 v) {
	return {v.x, v.y, v.z, 0.0f};
}

inline Vec3 unpacked(Float4 v) {
	return {v[0], v[1], v[2]};
}

void pack(const std::vector<Vec3> &from, std::vector<Float4> &to) {
	to.resize(from.size());

	for (size_t i = 0; i < from.size(); i++)
		to[i] = packed(from[i]);
}

template <typename Give>
__attribute__((always_inline)) inline void stretch_one(Lattice &lattice, size_t i, bool can_snap,
                                                       std::vector<Overload> &overloads,
                                                       const Give &give) {
	Beam &beam = lattice.beams[i];

	if (beam.broken) {
		give(i, beam, Float4{});

		return;
	}

	const Vec3 axis = lattice.position[beam.b] - lattice.position[beam.a];
	const float current = length(axis);

	if (current < MIN_LENGTH) {
		give(i, beam, Float4{});

		return;
	}

	const bool one_sided = beam.type != BEAM_NORMAL;
	const bool slack = one_sided && is_slack(beam, current);

	// A support stretched too far snaps
	if (slack && can_snap && beam.type == BEAM_SUPPORT &&
	    current > beam.rest * (1.0f + beam.reach)) {
		beam.broken = true;
		if (beam.break_group > 0)
			overloads.push_back({i, true});

		give(i, beam, Float4{});

		return;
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

		if (can_snap && (std::fabs(tension) > beam.strength || is_torn_apart(beam))) {
			beam.peak = tension;
			overloads.push_back({i});

			give(i, beam, Float4{});

			return;
		}
	}

	if (std::fabs(tension) > std::fabs(beam.peak))
		beam.peak = tension;

	give(i, beam, packed(normal * tension));
}

inline Float4 between(const std::vector<Float4> &nodes, const Beam &beam) {
	return nodes[beam.b] - nodes[beam.a];
}

inline bool needs_care(const Beam &beam) {
	return beam.broken || beam.type != BEAM_NORMAL;
}

static_assert(offsetof(Beam, spring) == offsetof(Beam, rest) + 4);
static_assert(offsetof(Beam, damp) == offsetof(Beam, rest) + 8);
static_assert(offsetof(Beam, peak) == offsetof(Beam, rest) + 12);

static_assert(offsetof(Beam, stretch_limit) == offsetof(Beam, squash_limit) + 4);
static_assert(offsetof(Beam, strength) == offsetof(Beam, squash_limit) + 8);

template <typename Give> bool stretch_four(Lattice &lattice, size_t first, const Give &give) {
	Beam *beams = &lattice.beams[first];

	if (needs_care(beams[0]) || needs_care(beams[1]) || needs_care(beams[2]) ||
	    needs_care(beams[3]))
		return false;

	const std::vector<Float4> &position = lattice.packed_position;
	const std::vector<Float4> &velocity = lattice.packed_velocity;

	const Float4 axis[LANES] = {between(position, beams[0]), between(position, beams[1]),
	                            between(position, beams[2]), between(position, beams[3])};
	const Float4 apart[LANES] = {between(velocity, beams[0]), between(velocity, beams[1]),
	                             between(velocity, beams[2]), between(velocity, beams[3])};

	Float4 x = axis[0], y = axis[1], z = axis[2], w = axis[3];
	transpose(x, y, z, w);

	Float4 vx = apart[0], vy = apart[1], vz = apart[2], vw = apart[3];
	transpose(vx, vy, vz, vw);

	const Float4 current = square_root(x * x + y * y + z * z);
	const Float4 shrink = 1.0f / current;

	const Float4 rate = vx * (x * shrink) + vy * (y * shrink) + vz * (z * shrink);

	Float4 rest = load4(&beams[0].rest);
	Float4 spring = load4(&beams[1].rest);

	Float4 damp = load4(&beams[2].rest);
	Float4 peak = load4(&beams[3].rest);

	transpose(rest, spring, damp, peak);

	Float4 squash = load4(&beams[0].squash_limit);
	Float4 stretched = load4(&beams[1].squash_limit);

	Float4 strength = load4(&beams[2].squash_limit);
	Float4 unused = load4(&beams[3].squash_limit);

	transpose(squash, stretched, strength, unused);

	const Float4 blend = {beams[0].damp_blend, beams[1].damp_blend, beams[2].damp_blend,
	                      beams[3].damp_blend};
	Float4 filtered = {beams[0].damp_speed, beams[1].damp_speed, beams[2].damp_speed,
	                   beams[3].damp_speed};
	filtered += blend * (rate - filtered);

	const Float4 damping = damp * (blend >= 1.0f ? rate : filtered);
	const Float4 tension = spring * (current - rest) + damping;

	const Float4 limit = lowest_of(lowest_of(squash, stretched), strength);
	const auto unusual = (current < MIN_LENGTH) | (absolute(tension) > limit);

	if (__builtin_reduce_or(unusual))
		return false;

	const Float4 strongest = absolute(tension) > absolute(peak) ? tension : peak;

	for (size_t lane = 0; lane < LANES; lane++) {
		Beam &beam = beams[lane];

		if (beam.damp_blend < 1.0f)
			beam.damp_speed = filtered[lane];

		beam.peak = strongest[lane];

		const Float4 normal = axis[lane] * shrink[lane];
		const Float4 pull = normal * tension[lane];
		give(first + lane, beam, pull);
	}

	return true;
}

template <typename Give>
// Works out each beam's pull
void stretch(Lattice &lattice, size_t from, size_t to, bool can_snap,
             std::vector<Overload> &overloads, const Give &give) {
	size_t i = from;

	for (; i + LANES <= to; i += LANES) {
		if (stretch_four(lattice, i, give))
			continue;

		for (size_t lane = 0; lane < LANES; lane++)
			stretch_one(lattice, i + lane, can_snap, overloads, give);
	}

	for (; i < to; i++)
		stretch_one(lattice, i, can_snap, overloads, give);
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

// Breaks every beam in a group
void snap_group(Lattice &lattice, int32_t group) {
	for (Beam &beam : lattice.beams)
		if (std::abs(beam.break_group) == group)
			beam.broken = true;
}

// Breaks beams one at a time, in order
void break_overloads(Lattice &lattice, const std::vector<Overload> &overloads) {
	for (const Overload &overload : overloads) {
		Beam &beam = lattice.beams[overload.beam];

		if (!overload.snapped) {
			if (beam.broken)
				continue;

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

	lattice.list_ends();

	lattice.pulls.resize(beams);
	std::vector<Overload> overloads[PARTS];

	workers.run(PARTS, [&](int part) {
		const size_t from = beams * part / PARTS;
		const size_t to = beams * (part + 1) / PARTS;

		stretch(lattice, from, to, can_snap, overloads[part],
		        [&](size_t i, const Beam &, Float4 pull) { lattice.pulls[i] = unpacked(pull); });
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
	pack(lattice.position, lattice.packed_position);
	pack(lattice.velocity, lattice.packed_velocity);

	if (worth_splitting(lattice) && workers.idle()) {
		split_beam_forces(lattice, can_snap);
		return;
	}

	pack(lattice.force, lattice.packed_force);

	std::vector<Overload> overloads;

	stretch(lattice, 0, lattice.beams.size(), can_snap, overloads,
	        [&](size_t, const Beam &beam, Float4 pull) {
		        lattice.packed_force[beam.a] += pull;
		        lattice.packed_force[beam.b] -= pull;
	        });

	for (size_t i = 0; i < lattice.force.size(); i++)
		lattice.force[i] = unpacked(lattice.packed_force[i]);

	break_overloads(lattice, overloads);
}

void fade_peaks(Lattice &lattice, float keep) {
	for (Beam &beam : lattice.beams)
		beam.peak *= keep;
}
