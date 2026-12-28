#include "softbody_sim.h"

#include <godot_cpp/core/class_db.hpp>

#include <algorithm>

namespace {
constexpr int INSTANCE_FLOATS = 16;

void write_instance(float *r_out, Vector3 p_x, Vector3 p_y, Vector3 p_z, Vector3 p_origin,
                    Color p_color) {
	const float values[INSTANCE_FLOATS] = {
	    float(p_x.x), float(p_y.x), float(p_z.x), float(p_origin.x),
	    float(p_x.y), float(p_y.y), float(p_z.y), float(p_origin.y),
	    float(p_x.z), float(p_y.z), float(p_z.z), float(p_origin.z),
	    p_color.r,    p_color.g,    p_color.b,    p_color.a,
	};

	std::copy(values, values + INSTANCE_FLOATS, r_out);
}

} // namespace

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

	ClassDB::bind_method(D_METHOD("get_node_buffer", "radius", "color"),
	                     &SoftBodySim::get_node_buffer);
	ClassDB::bind_method(
	    D_METHOD("get_beam_buffer", "radius", "full_force", "rest", "squashed", "stretched"),
	    &SoftBodySim::get_beam_buffer);

	ClassDB::bind_method(D_METHOD("fade_beam_peaks", "keep"), &SoftBodySim::fade_beam_peaks);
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

PackedFloat32Array SoftBodySim::get_node_buffer(float p_radius, Color p_color) const {
	const int count = lattice.position.size();

	PackedFloat32Array buffer;
	buffer.resize(count * INSTANCE_FLOATS);

	float *out = buffer.ptrw();

	const Vector3 x = Vector3(p_radius, 0.0f, 0.0f);
	const Vector3 y = Vector3(0.0f, p_radius, 0.0f);
	const Vector3 z = Vector3(0.0f, 0.0f, p_radius);

	for (int i = 0; i < count; i++)
		write_instance(out + i * INSTANCE_FLOATS, x, y, z, get_node_position(i), p_color);

	return buffer;
}

PackedFloat32Array SoftBodySim::get_beam_buffer(float p_radius, float p_full_force, Color p_rest,
                                                Color p_squashed, Color p_stretched) const {
	const int count = lattice.beams.size();

	PackedFloat32Array buffer;
	buffer.resize(count * INSTANCE_FLOATS);

	float *out = buffer.ptrw();

	for (int i = 0; i < count; i++) {
		const Beam &beam = lattice.beams[i];

		const Vector3 a = get_node_position(beam.a);
		const Vector3 b = get_node_position(beam.b);

		const Vector3 along = b - a;
		const Vector3 direction = along.normalized();

		const Vector3 helper =
		    std::fabs(direction.z) < 0.9f ? Vector3(0.0f, 0.0f, 1.0f) : Vector3(1.0f, 0.0f, 0.0f);
		const Vector3 side = direction.cross(helper).normalized();

		const float share = std::min(std::fabs(beam.peak) / p_full_force, 1.0f);
		const Color color = p_rest.lerp(beam.peak < 0.0f ? p_squashed : p_stretched, share);

		write_instance(out + i * INSTANCE_FLOATS, side * p_radius, along,
		               side.cross(direction) * p_radius, (a + b) * 0.5f, color);
	}

	return buffer;
}

void SoftBodySim::fade_beam_peaks(float p_keep) {
	for (Beam &beam : lattice.beams)
		beam.peak *= p_keep;
}