#include "bindings/draw/beam_buffer.h"

#include "bindings/common/convert.h"
#include "bindings/draw/instance.h"

#include <algorithm>

using namespace godot;

namespace {
constexpr float FULL_BENT_SHARE = 0.05f;

constexpr float ROPE_SHARE = 0.5f;
constexpr float IDLE_SHARE = 0.35f;

constexpr int ROPE_SEGMENTS = 12;

float rope_sag(const Beam &beam, float length) {
	return std::sqrt(0.1875f * std::max(beam.rest * beam.rest - length * length, 0.0f));
}

void write_segment(float *r_out, Vector3 a, Vector3 b, float thickness, Color color) {
	const Vector3 along = b - a;
	const Vector3 direction = along.normalized();

	const Vector3 helper =
	    std::fabs(direction.z) < 0.9f ? Vector3(0.0f, 0.0f, 1.0f) : Vector3(1.0f, 0.0f, 0.0f);
	const Vector3 side = direction.cross(helper).normalized();

	write_instance(r_out, side * thickness, along, side.cross(direction) * thickness,
	               (a + b) * 0.5f, color);
}
} // namespace

PackedFloat32Array beam_buffer(const Lattice &lattice, float radius, float full_force, Color rest,
                               Color squashed, Color stretched, Color bent, Color broken,
                               float broken_radius, Color support, Color rope, float floor_height) {
	int count = lattice.beams.size();
	for (const Beam &beam : lattice.beams)
		if (beam.type == BEAM_ROPE)
			count += ROPE_SEGMENTS - 1;

	PackedFloat32Array buffer;
	buffer.resize(count * INSTANCE_FLOATS);

	float *out = buffer.ptrw();

	for (const Beam &beam : lattice.beams) {
		const Vector3 a = world_position(lattice, beam.a);
		const Vector3 b = world_position(lattice, beam.b);
		const float current = (b - a).length();

		const Color plain = beam.type == BEAM_SUPPORT ? support
		                    : beam.type == BEAM_ROPE  ? rope
		                                              : rest;

		const float strain = std::fabs(beam.rest / beam.original - 1.0f);
		const Color base = plain.lerp(bent, std::min(strain / FULL_BENT_SHARE, 1.0f));

		const float share =
		    std::min(std::fabs(beam.peak) / std::min(full_force, beam.deform), 1.0f);
		Color color = base.lerp(beam.peak < 0.0f ? squashed : stretched, share * share);

		float thickness = radius;
		if (beam.type == BEAM_ROPE)
			thickness *= ROPE_SHARE;
		else if (is_slack(beam, current))
			thickness *= IDLE_SHARE;

		if (beam.broken) {
			color = broken;
			thickness = std::max(broken_radius, 0.0f);
		}

		const int parts = beam.type == BEAM_ROPE ? ROPE_SEGMENTS : 1;
		const float sag = parts > 1 && !beam.broken ? rope_sag(beam, current) : 0.0f;

		Vector3 from = a;
		for (int k = 1; k <= parts; k++) {
			const float t = static_cast<float>(k) / parts;

			Vector3 to = a.lerp(b, t);
			const float lowest = std::min(float(to.y), floor_height - radius);
			to.y = std::max(float(to.y) - 4.0f * sag * t * (1.0f - t), lowest);

			if (beam.broken && broken_radius <= 0.0f)
				write_instance(out, Vector3(), Vector3(), Vector3(), from, color);
			else
				write_segment(out, from, to, thickness, color);

			out += INSTANCE_FLOATS;
			from = to;
		}
	}

	return buffer;
}