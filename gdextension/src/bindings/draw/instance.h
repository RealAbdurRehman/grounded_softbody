#pragma once

#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <algorithm>

constexpr int INSTANCE_FLOATS = 16;

// Data for one drawn mesh
inline void write_instance(float *r_out, godot::Vector3 p_x, godot::Vector3 p_y, godot::Vector3 p_z,
                           godot::Vector3 p_origin, godot::Color p_color) {
	const float values[INSTANCE_FLOATS] = {
	    float(p_x.x), float(p_y.x), float(p_z.x), float(p_origin.x),
	    float(p_x.y), float(p_y.y), float(p_z.y), float(p_origin.y),
	    float(p_x.z), float(p_y.z), float(p_z.z), float(p_origin.z),
	    p_color.r,    p_color.g,    p_color.b,    p_color.a,
	};

	std::copy(values, values + INSTANCE_FLOATS, r_out);
}
