#pragma once

#include "core/elements/beam.h"

#include <algorithm>

constexpr float MIN_REST_SHARE = 0.1f;

// Bends a beam pushed or pulled too hard
inline float apply_yield(Beam &beam, float length, float tension) {
	if (tension < -beam.squash_limit && length < beam.rest) {
		const float give = beam.squash_limit * (1.0f - beam.plastic) / beam.spring;
		const float rest = std::max(length + give, beam.original * MIN_REST_SHARE);

		const float eased = 0.5f * (tension - beam.squash_limit);

		if (rest < beam.rest) {
			beam.squash_limit *= beam.rest / rest;
			beam.rest = rest;
		}

		return eased;
	}

	if (tension > beam.stretch_limit && length > beam.rest) {
		const float give = beam.stretch_limit * (1.0f - beam.plastic) / beam.spring;
		const float rest = length - give;

		const float eased = 0.5f * (tension + beam.stretch_limit);

		if (rest > beam.rest) {
			// Stretching weakens it
			beam.strength -= beam.spring * (rest - beam.rest);
			beam.stretch_limit *= rest / beam.rest;

			beam.rest = rest;
		}

		return eased;
	}

	return tension;
}