#include "bindings/sim/softbody_sim.h"

#include "bindings/common/convert.h"
#include "core/interaction/pick.h"

int SoftBodySim::pick_node(Vector3 p_from, Vector3 p_direction, float p_radius) const {
	finish_step();

	const Vec3 from = lattice.to_local(p_from.x, p_from.y, p_from.z);

	return pick(lattice, from, to_vec3(p_direction.normalized()), p_radius);
}

void SoftBodySim::grab_node(int p_node, Vector3 p_target, bool p_rip) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.position.size());

	solver.grab.hold(lattice, p_node, p_target.x, p_target.y, p_target.z, p_rip);
}

void SoftBodySim::release_node() {
	finish_step();

	solver.grab.release();
}
