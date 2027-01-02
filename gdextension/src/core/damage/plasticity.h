#pragma once

#include "core/elements/beam.h"

#include <algorithm>

constexpr float MIN_REST_SHARE = 0.1f;

constexpr float HARDENING = 5.0f;     // How fast a bent beam gets harder
constexpr float MAX_HARDENING = 2.0f; // Never more than twice as hard

constexpr float GIVE_RANGE = 0.1f;    // How quickly a crushed beam gives up
constexpr float TEAR_STRETCH = 0.25f; // Tears once this much longer

// Bends a beam pushed or pulled too hard
inline float apply_yield(Beam &beam, float length, float tension) {
	const float elastic = beam.spring * (length - beam.rest);
	const float before = beam.rest;

	const float most = beam.deform * MAX_HARDENING;

	if (elastic < -beam.squash_limit) {
		beam.rest =
		    std::max(length + beam.squash_limit / beam.spring, beam.original * MIN_REST_SHARE);

		const float bent = (before - beam.rest) / beam.original;
		const float gained = beam.deform * bent;

		if (beam.plastic > 0.0f)
			beam.squash_limit = std::max(beam.deform * (1.0f - beam.plastic),
			                             beam.squash_limit - gained * beam.plastic / GIVE_RANGE);
		else
			beam.squash_limit = std::min(most, beam.squash_limit + gained * HARDENING);

	} else if (elastic > beam.stretch_limit) {
		beam.rest = length - beam.stretch_limit / beam.spring;

		const float bent = (beam.rest - before) / beam.original;
		beam.stretch_limit = std::min(most, beam.stretch_limit + beam.deform * bent * HARDENING);
	}

	return tension + beam.spring * (before - beam.rest);
}

inline bool is_torn_apart(const Beam &beam) {
	return beam.rest > beam.original * (1.0f + TEAR_STRETCH);
}
