#pragma once

#include "core/collision/grip.h"
#include "core/lattice.h"

#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/vector4.hpp>

inline godot::Vector3 to_vector3(Vec3 v) {
	return godot::Vector3(v.x, v.y, v.z);
}

inline Vec3 to_vec3(godot::Vector3 v) {
	return {float(v.x), float(v.y), float(v.z)};
}

inline Grip to_grip(godot::Vector4 v) {
	if (v.x < 0.0f)
		return {};

	return {float(v.x), float(v.y), std::max(float(v.z), 0.01f), float(v.w)};
}

inline godot::Vector3 world_position(const Lattice &lattice, int node) {
	const Vec3 p = lattice.position[node];

	return godot::Vector3(lattice.origin[0] + p.x, lattice.origin[1] + p.y,
	                      lattice.origin[2] + p.z);
}
