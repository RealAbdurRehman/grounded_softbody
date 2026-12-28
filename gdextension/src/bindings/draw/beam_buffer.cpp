#include "bindings/draw/beam_buffer.h"

#include "bindings/common/convert.h"
#include "bindings/draw/instance.h"

#include <algorithm>

using namespace godot;

namespace {
constexpr float FULL_BENT_SHARE = 0.05f;
} // namespace

PackedFloat32Array beam_buffer(const Lattice &lattice, float radius, float full_force, Color rest,
                               Color squashed, Color stretched, Color bent, Color broken,
                               float broken_radius) {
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

		const float strain = std::fabs(beam.rest / beam.original - 1.0f);
		const Color base = rest.lerp(bent, std::min(strain / FULL_BENT_SHARE, 1.0f));

		const float share =
		    std::min(std::fabs(beam.peak) / std::min(full_force, beam.deform), 1.0f);
		Color color = base.lerp(beam.peak < 0.0f ? squashed : stretched, share * share);

		float thickness = radius;
		Vector3 span = along;

		if (beam.broken) {
			color = broken;
			thickness = broken_radius;

			if (broken_radius <= 0.0f)
				span = Vector3();
		}

		write_instance(out + i * INSTANCE_FLOATS, side * thickness, span,
		               side.cross(direction) * thickness, (a + b) * 0.5f, color);
	}

	return buffer;
}