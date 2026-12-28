#include "softbody_sim.h"

#include <godot_cpp/core/class_db.hpp>

// Makes these callable from GDScript
void SoftBodySim::_bind_methods() {
	ClassDB::bind_method(D_METHOD("add_node", "position", "mass"), &SoftBodySim::add_node);
	ClassDB::bind_method(D_METHOD("add_beam", "a", "b", "spring", "damp"), &SoftBodySim::add_beam);
	ClassDB::bind_method(D_METHOD("set_floor", "height", "friction"), &SoftBodySim::set_floor);

	ClassDB::bind_method(D_METHOD("advance", "delta"), &SoftBodySim::advance);

	ClassDB::bind_method(D_METHOD("get_node_position", "node"), &SoftBodySim::get_node_position);
	ClassDB::bind_method(D_METHOD("get_node_velocity", "node"), &SoftBodySim::get_node_velocity);

	ClassDB::bind_method(D_METHOD("set_node_velocity", "node", "velocity"),
	                     &SoftBodySim::set_node_velocity);
	ClassDB::bind_method(D_METHOD("get_beam_length", "beam"), &SoftBodySim::get_beam_length);

	ClassDB::bind_method(D_METHOD("get_stability"), &SoftBodySim::get_stability);
	ClassDB::bind_method(D_METHOD("has_exploded"), &SoftBodySim::has_exploded);
}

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
	lattice.floor_height = p_height;
	lattice.friction = p_friction;
}

int SoftBodySim::advance(double p_delta) {
	return lattice.advance(p_delta);
}

Vector3 SoftBodySim::get_node_position(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, lattice.position.size(), Vector3());
	const Vec3 p = lattice.position[p_node];

	return Vector3(lattice.origin[0] + p.x, lattice.origin[1] + p.y, lattice.origin[2] + p.z);
}

Vector3 SoftBodySim::get_node_velocity(int p_node) const {
	ERR_FAIL_INDEX_V(p_node, lattice.velocity.size(), Vector3());
	const Vec3 v = lattice.velocity[p_node];

	return Vector3(v.x, v.y, v.z);
}

void SoftBodySim::set_node_velocity(int p_node, Vector3 p_velocity) {
	ERR_FAIL_INDEX(p_node, lattice.velocity.size());

	lattice.velocity[p_node] = {float(p_velocity.x), float(p_velocity.y), float(p_velocity.z)};
}

float SoftBodySim::get_beam_length(int p_beam) const {
	ERR_FAIL_INDEX_V(p_beam, lattice.beams.size(), 0.0f);
	const Beam &beam = lattice.beams[p_beam];

	return length(lattice.position[beam.b] - lattice.position[beam.a]);
}

float SoftBodySim::get_stability() const {
	return lattice.stability();
}

bool SoftBodySim::has_exploded() const {
	return lattice.exploded;
}