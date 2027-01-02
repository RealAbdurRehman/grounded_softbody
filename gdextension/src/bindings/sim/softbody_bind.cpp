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
	                     &SoftBodySim::set_beam_type, DEFVAL(4.0f));
	ClassDB::bind_method(D_METHOD("set_beam_length", "beam", "length"),
	                     &SoftBodySim::set_beam_length);
	ClassDB::bind_method(D_METHOD("set_beam_damp_cutoff", "beam", "hz"),
	                     &SoftBodySim::set_beam_damp_cutoff);
	ClassDB::bind_method(D_METHOD("set_beam_break_group", "beam", "group", "only_follows"),
	                     &SoftBodySim::set_beam_break_group, DEFVAL(false));

	ClassDB::bind_method(D_METHOD("add_to_node_group", "group", "node"),
	                     &SoftBodySim::add_to_node_group);
	ClassDB::bind_method(D_METHOD("add_to_beam_group", "group", "beam"),
	                     &SoftBodySim::add_to_beam_group);
	ClassDB::bind_method(D_METHOD("get_node_group", "group"), &SoftBodySim::get_node_group);
	ClassDB::bind_method(D_METHOD("get_beam_group", "group"), &SoftBodySim::get_beam_group);

	ClassDB::bind_method(D_METHOD("set_node_grip", "node", "grip"), &SoftBodySim::set_node_grip);
	ClassDB::bind_method(D_METHOD("set_node_coefs", "node", "surface", "volume"),
	                     &SoftBodySim::set_node_coefs);
	ClassDB::bind_method(D_METHOD("set_thickness", "thickness"), &SoftBodySim::set_thickness);

	ClassDB::bind_method(D_METHOD("set_air_drag", "coefficient"), &SoftBodySim::set_air_drag);

	ClassDB::bind_method(D_METHOD("set_node_fixed", "node", "fixed"), &SoftBodySim::set_node_fixed,
	                     DEFVAL(true));
	ClassDB::bind_method(D_METHOD("set_node_ignores_ground", "node", "ignores"),
	                     &SoftBodySim::set_node_ignores_ground, DEFVAL(true));

	ClassDB::bind_method(D_METHOD("add_collider", "shape", "transform", "grip"),
	                     &SoftBodySim::add_collider);
	ClassDB::bind_method(D_METHOD("add_soft_ground", "shape", "transform", "grip", "fluid", "bed"),
	                     &SoftBodySim::add_soft_ground);

	ClassDB::bind_method(D_METHOD("set_body", "id", "transform", "centre", "inv_mass", "inertia",
	                              "velocity", "spin", "gravity", "grip"),
	                     &SoftBodySim::set_body);
	ClassDB::bind_method(D_METHOD("add_body_shape", "id", "shape", "transform"),
	                     &SoftBodySim::add_body_shape);
	ClassDB::bind_method(D_METHOD("add_body_support", "id", "point", "normal", "velocity"),
	                     &SoftBodySim::add_body_support);

	ClassDB::bind_method(D_METHOD("get_body_impulse", "id"), &SoftBodySim::get_body_impulse);
	ClassDB::bind_method(D_METHOD("get_body_twist", "id"), &SoftBodySim::get_body_twist);
	ClassDB::bind_method(D_METHOD("get_bounds", "ahead"), &SoftBodySim::get_bounds);

	ClassDB::bind_method(D_METHOD("advance", "delta"), &SoftBodySim::advance);
	ClassDB::bind_static_method("SoftBodySim", D_METHOD("advance_together", "sims", "delta"),
	                            &SoftBodySim::advance_together);
	ClassDB::bind_static_method("SoftBodySim", D_METHOD("start_step"), &SoftBodySim::start_step);

	ClassDB::bind_method(D_METHOD("get_node_position", "node"), &SoftBodySim::get_node_position);
	ClassDB::bind_method(D_METHOD("get_node_velocity", "node"), &SoftBodySim::get_node_velocity);

	ClassDB::bind_method(D_METHOD("set_node_velocity", "node", "velocity"),
	                     &SoftBodySim::set_node_velocity);
	ClassDB::bind_method(D_METHOD("get_beam_length", "beam"), &SoftBodySim::get_beam_length);

	ClassDB::bind_method(D_METHOD("get_stability"), &SoftBodySim::get_stability);
	ClassDB::bind_method(D_METHOD("has_exploded"), &SoftBodySim::has_exploded);
	ClassDB::bind_method(D_METHOD("is_asleep"), &SoftBodySim::is_asleep);

	ClassDB::bind_method(D_METHOD("pick_node", "from", "direction", "radius"),
	                     &SoftBodySim::pick_node);
	ClassDB::bind_method(D_METHOD("grab_node", "node", "target", "rip"), &SoftBodySim::grab_node);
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
