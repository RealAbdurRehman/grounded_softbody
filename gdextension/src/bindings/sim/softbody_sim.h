#pragma once

#include "core/lattice.h"
#include "core/solver.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/core/binder_common.hpp>
#include <godot_cpp/templates/hash_map.hpp>
#include <godot_cpp/variant/typed_array.hpp>

using namespace godot;

// Lets Godot use the solver
class SoftBodySim : public RefCounted {
	GDCLASS(SoftBodySim, RefCounted)

	Lattice lattice;
	Solver solver; // The solver itself

	Lattice shown;
	int shown_grab = -1;
	bool shown_exploded = false;

	bool stepping = false;
	float fade_later = 1.0f;

	// Groups by name
	HashMap<StringName, int32_t> break_ids;
	HashMap<StringName, PackedInt32Array> node_groups;
	HashMap<StringName, PackedInt32Array> beam_groups;

	const Lattice &seen() const;

  protected:
	static void _bind_methods();

  public:
	~SoftBodySim();

	static void finish_step();
	static void start_step();

	int add_node(Vector3 p_position, float p_mass);
	int add_beam(int p_a, int p_b, float p_spring, float p_damp);
	int add_triangle(int p_a, int p_b, int p_c);

	void set_beam_limits(int p_beam, float p_deform, float p_strength, float p_plastic);
	void set_beam_type(int p_beam, BeamType p_type, float p_reach);
	void set_beam_length(int p_beam, float p_length);
	void set_beam_damp_cutoff(int p_beam, float p_hz);
	void set_beam_break_group(int p_beam, const StringName &p_group,
	                          bool p_only_follows); // Turns the name into a number

	void add_to_node_group(const StringName &p_group, int p_node); // Named lists for scripts
	void add_to_beam_group(const StringName &p_group, int p_beam);

	PackedInt32Array get_node_group(const StringName &p_group) const;
	PackedInt32Array get_beam_group(const StringName &p_group) const;

	void set_node_grip(int p_node, float p_grip);
	void set_node_coefs(int p_node, float p_surface, float p_volume);
	void set_thickness(float p_thickness);

	void set_air_drag(float p_coefficient);

	void set_node_fixed(int p_node, bool p_fixed);
	void set_node_ignores_ground(int p_node, bool p_ignores);

	void add_collider(const Ref<Shape3D> &p_shape, Transform3D p_transform, Vector4 p_grip);
	void add_soft_ground(const Ref<Shape3D> &p_shape, Transform3D p_transform, Vector4 p_grip,
	                     Vector4 p_fluid, Vector2 p_bed);

	bool set_body(int64_t p_id, Transform3D p_transform, Vector3 p_centre, float p_inv_mass,
	              Basis p_inertia, Vector3 p_velocity, Vector3 p_spin, Vector3 p_gravity,
	              Vector4 p_grip);
	void add_body_shape(int64_t p_id, const Ref<Shape3D> &p_shape, Transform3D p_transform);
	void add_body_support(int64_t p_id, Vector3 p_point, Vector3 p_normal, Vector3 p_velocity);

	Vector3 get_body_impulse(int64_t p_id);
	Vector3 get_body_twist(int64_t p_id);
	AABB get_bounds(double p_ahead) const;

	int advance(double p_delta);
	static void advance_together(const TypedArray<SoftBodySim> &p_sims, double p_delta);

	Vector3 get_node_position(int p_node) const;
	Vector3 get_node_velocity(int p_node) const;

	void set_node_velocity(int p_node, Vector3 p_velocity);
	float get_beam_length(int p_beam) const;

	float get_stability() const;
	bool has_exploded() const;
	bool is_asleep() const;

	int pick_node(Vector3 p_from, Vector3 p_direction, float p_radius) const;
	void grab_node(int p_node, Vector3 p_target, bool p_rip);
	void release_node();

	PackedFloat32Array get_node_buffer(float p_radius, Color p_color, Color p_grabbed) const;
	PackedFloat32Array get_beam_buffer(float p_radius, float p_full_force, Color p_rest,
	                                   Color p_squashed, Color p_stretched, Color p_bent,
	                                   Color p_broken, float p_broken_radius, Color p_support,
	                                   Color p_rope) const;

	void fade_beam_peaks(float p_keep);
};

VARIANT_ENUM_CAST(BeamType);
