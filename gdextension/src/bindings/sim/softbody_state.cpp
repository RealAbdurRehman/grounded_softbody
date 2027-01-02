#include "bindings/sim/softbody_sim.h"

#include "bindings/common/convert.h"
#include "core/checks/stability.h"

#include <algorithm>

Vector3 SoftBodySim::get_node_position(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, seen().position.size(), Vector3());

	return world_position(seen(), p_node);
}

Vector3 SoftBodySim::get_node_velocity(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, seen().velocity.size(), Vector3());

	return to_vector3(seen().velocity[p_node]);
}

void SoftBodySim::set_node_velocity(int p_node, Vector3 p_velocity) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.velocity.size());

	lattice.velocity[p_node] = to_vec3(p_velocity);
}

AABB SoftBodySim::get_bounds(double p_ahead) const {
	finish_step();

	if (lattice.position.empty())
		return AABB();

	AABB bounds(world_position(lattice, 0), Vector3());
	float fastest = 0.0f;

	for (size_t i = 0; i < lattice.position.size(); i++) {
		bounds.expand_to(world_position(lattice, i));
		fastest = std::max(fastest, length(lattice.velocity[i]));
	}

	return bounds.grow(solver.colliders.radius + fastest * p_ahead);
}

float SoftBodySim::get_beam_length(int p_beam) const {
	finish_step();

	ERR_FAIL_INDEX_V(p_beam, lattice.beams.size(), 0.0f);
	const Beam &beam = lattice.beams[p_beam];

	return length(lattice.position[beam.b] - lattice.position[beam.a]);
}

float SoftBodySim::get_stability() const {
	finish_step();

	return beam_stability(lattice);
}

bool SoftBodySim::has_exploded() const {
	return stepping ? shown_exploded : solver.exploded;
}

bool SoftBodySim::is_asleep() const {
	return solver.asleep;
}
