#include "bindings/sim/softbody_sim.h"

#include "bindings/draw/beam_buffer.h"
#include "bindings/draw/node_buffer.h"
#include "core/forces/beams.h"

PackedFloat32Array SoftBodySim::get_node_buffer(float p_radius, Color p_color,
                                                Color p_grabbed) const {
	const int grabbed = stepping ? shown_grab : solver.grab.node;

	return node_buffer(seen(), p_radius, p_color, grabbed, p_grabbed);
}

PackedFloat32Array SoftBodySim::get_beam_buffer(float p_radius, float p_full_force, Color p_rest,
                                                Color p_squashed, Color p_stretched, Color p_bent,
                                                Color p_broken, float p_broken_radius,
                                                Color p_support, Color p_rope) const {
	return beam_buffer(seen(), p_radius, p_full_force, p_rest, p_squashed, p_stretched, p_bent,
	                   p_broken, p_broken_radius, p_support, p_rope);
}

void SoftBodySim::fade_beam_peaks(float p_keep) {
	if (stepping)
		fade_later *= p_keep;
	else
		fade_peaks(lattice, p_keep);
}
