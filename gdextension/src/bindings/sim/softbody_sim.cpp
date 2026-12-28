#include "bindings/sim/softbody_sim.h"

int SoftBodySim::add_node(Vector3 p_position, float p_mass) {
	ERR_FAIL_COND_V_MSG(p_mass <= 0.0f, -1, "Node mass must be above zero.");

	return lattice.add_node(p_position.x, p_position.y, p_position.z, p_mass);
}

int SoftBodySim::add_beam(int p_a, int p_b, float p_spring, float p_damp) {
	ERR_FAIL_INDEX_V(p_a, lattice.position.size(), -1);
	ERR_FAIL_INDEX_V(p_b, lattice.position.size(), -1);
	ERR_FAIL_COND_V_MSG(p_a == p_b, -1, "A beam needs two different nodes.");

	return lattice.add_beam(p_a, p_b, p_spring, p_damp);
}

void SoftBodySim::set_floor(float p_height, float p_friction) {
	solver.floor = {p_height, p_friction};
}

int SoftBodySim::advance(double p_delta) {
	return solver.advance(lattice, p_delta);
}