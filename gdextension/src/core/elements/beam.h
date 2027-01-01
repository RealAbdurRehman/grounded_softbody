#pragma once

#include <algorithm>

#include <cmath>
#include <cstdint>

enum BeamType : uint8_t {
	BEAM_NORMAL,
	BEAM_SUPPORT, // Only pushes
	BEAM_ROPE     // Only pulls
};

// Damped spring between two nodes
struct Beam {
	int32_t a;
	int32_t b;

	float rest;   // Natural length
	float spring; // Stiffness
	float damp;

	float peak = 0.0f; // Strongest recent force

	float original = 0.0f; // Original length

	float deform = INFINITY;

	float squash_limit = INFINITY;  // Push that bends beam
	float stretch_limit = INFINITY; // Pull that bends beam
	float strength = INFINITY;      // Force that snaps beam

	float plastic = 0.0f; // 0 keeps resisting, 1 gives way
	float reach = 4.0f;   // Support beams snap past this stretch

	float damp_blend = 1.0f;
	float damp_speed = 0.0f;

	// Beam snaps with its group, below 0 only follows
	int32_t break_group = 0;

	BeamType type = BEAM_NORMAL;
	bool broken = false;
};

inline bool is_slack(const Beam &beam, float length) {
	return (beam.type == BEAM_ROPE && length <= beam.rest) ||
	       (beam.type == BEAM_SUPPORT && length >= beam.rest);
}

inline float one_way(BeamType type, float tension) {
	if (type == BEAM_ROPE)
		return std::max(tension, 0.0f);

	if (type == BEAM_SUPPORT)
		return std::min(tension, 0.0f);

	return tension;
}

inline float damping_speed(Beam &beam, float speed) {
	if (beam.damp_blend >= 1.0f)
		return speed;

	beam.damp_speed += beam.damp_blend * (speed - beam.damp_speed);
	return beam.damp_speed;
}

inline float fast_damp(const Beam &beam) {
	return beam.damp * beam.damp_blend / (2.0f - beam.damp_blend);
}
