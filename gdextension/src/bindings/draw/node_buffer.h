#pragma once

#include "core/lattice.h"

#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>

godot::PackedFloat32Array node_buffer(const Lattice &lattice, float radius, godot::Color color,
                                      int grabbed, godot::Color grabbed_color);
