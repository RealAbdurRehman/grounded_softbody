#include "bindings/sim/softbody_sim.h"

#include <godot_cpp/core/class_db.hpp>

// Makes these callable from GDScript
void SoftBodySim::_bind_methods() {
	ClassDB::bind_method(D_METHOD("add_node", "position", "mass"), &SoftBodySim::add_node);
	ClassDB::bind_method(D_METHOD("add_beam", "a", "b", "spring", "damp"), &SoftBodySim::add_beam);
	ClassDB::bind_method(D_METHOD("add_triangle", "a", "b", "c"), &SoftBodySim::add_triangle);

	ClassDB::bind_method(D_METHOD("set_beam_limits", "beam", "deform", "strength", "plastic"),
	                     &SoftBodySim::set_beam_limits);
	ClassDB::bind_method(D_METHOD("set_beam_type", "beam", "type", "reach"),
	                     &SoftBodySim::set_beam_type, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("set_beam_length", "beam", "length"),
	                     &SoftBodySim::set_beam_length);
	ClassDB::bind_method(D_METHOD("set_beam_damp_cutoff", "beam", "hz"),
	                     &SoftBodySim::set_beam_damp_cutoff);

	ClassDB::bind_method(D_METHOD("set_floor", "height", "friction"), &SoftBodySim::set_floor);
	ClassDB::bind_method(D_METHOD("set_node_radius", "radius"), &SoftBodySim::set_node_radius);
	ClassDB::bind_method(D_METHOD("add_collider", "shape", "transform"),
	                     &SoftBodySim::add_collider);

	ClassDB::bind_method(D_METHOD("advance", "delta"), &SoftBodySim::advance);

	ClassDB::bind_method(D_METHOD("get_node_position", "node"), &SoftBodySim::get_node_position);
	ClassDB::bind_method(D_METHOD("get_node_velocity", "node"), &SoftBodySim::get_node_velocity);

	ClassDB::bind_method(D_METHOD("set_node_velocity", "node", "velocity"),
	                     &SoftBodySim::set_node_velocity);
	ClassDB::bind_method(D_METHOD("get_beam_length", "beam"), &SoftBodySim::get_beam_length);

	ClassDB::bind_method(D_METHOD("get_stability"), &SoftBodySim::get_stability);
	ClassDB::bind_method(D_METHOD("has_exploded"), &SoftBodySim::has_exploded);

	ClassDB::bind_method(D_METHOD("pick_node", "from", "direction", "radius"),
	                     &SoftBodySim::pick_node);
	ClassDB::bind_method(D_METHOD("grab_node", "node", "target"), &SoftBodySim::grab_node);
	ClassDB::bind_method(D_METHOD("release_node"), &SoftBodySim::release_node);

	ClassDB::bind_method(D_METHOD("get_node_buffer", "radius", "color", "grabbed"),
	                     &SoftBodySim::get_node_buffer);
	ClassDB::bind_method(D_METHOD("get_beam_buffer", "radius", "full_force", "rest", "squashed",
	                              "stretched", "bent", "broken", "broken_radius", "support",
	                              "rope"),
	                     &SoftBodySim::get_beam_buffer);

	ClassDB::bind_method(D_METHOD("fade_beam_peaks", "keep"), &SoftBodySim::fade_beam_peaks);

	BIND_ENUM_CONSTANT(BEAM_NORMAL);
	BIND_ENUM_CONSTANT(BEAM_SUPPORT);
	BIND_ENUM_CONSTANT(BEAM_ROPE);
}