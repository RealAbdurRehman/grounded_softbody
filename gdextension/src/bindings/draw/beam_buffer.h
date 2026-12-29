#pragma once

#include "core/lattice.h"

#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>

godot::PackedFloat32Array beam_buffer(const Lattice &lattice, float radius, float full_force,
                                      godot::Color rest, godot::Color squashed,
                                      godot::Color stretched, godot::Color bent,
                                      godot::Color broken, float broken_radius,
                                      godot::Color support, godot::Color rope, float floor_height);