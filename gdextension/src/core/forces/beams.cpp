#include "core/forces/beams.h"

#include "core/common/constants.h"
#include "core/damage/plasticity.h"

void apply_beam_forces(Lattice &lattice, bool can_snap) {
	for (Beam &beam : lattice.beams) {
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

		const Vec3 pull = normal * tension;
		lattice.force[beam.a] = lattice.force[beam.a] + pull;
		lattice.force[beam.b] = lattice.force[beam.b] - pull;
	}
}

void fade_peaks(Lattice &lattice, float keep) {
	for (Beam &beam : lattice.beams)
		beam.peak *= keep;
}