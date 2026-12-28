#pragma once

#include "core/lattice.h"

#include <godot_cpp/variant/vector3.hpp>

inline godot::Vector3 to_vector3(Vec3 v) {
	return godot::Vector3(v.x, v.y, v.z);
}

inline Vec3 to_vec3(godot::Vector3 v) {
	return {float(v.x), float(v.y), float(v.z)};
}

inline godot::Vector3 world_position(const Lattice &lattice, int node) {
	const Vec3 p = lattice.position[node];

	return godot::Vector3(lattice.origin[0] + p.x, lattice.origin[1] + p.y,
	                      lattice.origin[2] + p.z);
}