#include "bindings/draw/beam_buffer.h"

#include "bindings/common/convert.h"
#include "bindings/draw/instance.h"

#include <algorithm>

using namespace godot;

PackedFloat32Array beam_buffer(const Lattice &lattice, float radius, float full_force, Color rest,
                               Color squashed, Color stretched) {
	const int count = lattice.beams.size();

	PackedFloat32Array buffer;
	buffer.resize(count * INSTANCE_FLOATS);

	float *out = buffer.ptrw();

	for (int i = 0; i < count; i++) {
		const Beam &beam = lattice.beams[i];

		const Vector3 a = world_position(lattice, beam.a);
		const Vector3 b = world_position(lattice, beam.b);

		const Vector3 along = b - a;
		const Vector3 direction = along.normalized();

		const Vector3 helper =
		    std::fabs(direction.z) < 0.9f ? Vector3(0.0f, 0.0f, 1.0f) : Vector3(1.0f, 0.0f, 0.0f);
		const Vector3 side = direction.cross(helper).normalized();

		const float share = std::min(std::fabs(beam.peak) / full_force, 1.0f);
		const Color color = rest.lerp(beam.peak < 0.0f ? squashed : stretched, share);

		write_instance(out + i * INSTANCE_FLOATS, side * radius, along,
		               side.cross(direction) * radius, (a + b) * 0.5f, color);
	}

	return buffer;
}