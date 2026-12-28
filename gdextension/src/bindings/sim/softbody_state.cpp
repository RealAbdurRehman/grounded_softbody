#include "bindings/sim/softbody_sim.h"

#include "bindings/common/convert.h"
#include "core/checks/stability.h"

Vector3 SoftBodySim::get_node_position(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, lattice.position.size(), Vector3());

	return world_position(lattice, p_node);
}

Vector3 SoftBodySim::get_node_velocity(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, lattice.velocity.size(), Vector3());

	return to_vector3(lattice.velocity[p_node]);
}

void SoftBodySim::set_node_velocity(int p_node, Vector3 p_velocity) {
	ERR_FAIL_INDEX(p_node, lattice.velocity.size());

	lattice.velocity[p_node] = to_vec3(p_velocity);
}

float SoftBodySim::get_beam_length(int p_beam) const {
	ERR_FAIL_INDEX_V(p_beam, lattice.beams.size(), 0.0f);
	const Beam &beam = lattice.beams[p_beam];

	return length(lattice.position[beam.b] - lattice.position[beam.a]);
}

float SoftBodySim::get_stability() const {
	return beam_stability(lattice);
}

bool SoftBodySim::has_exploded() const {
	return solver.exploded;
}