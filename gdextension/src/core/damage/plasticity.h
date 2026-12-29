#pragma once

#include "core/elements/beam.h"

#include <algorithm>

constexpr float MIN_REST_SHARE = 0.1f;
constexpr float SQUASH_SNAP_SHARE = 0.32f;

inline void apply_yield(Beam &beam, float length) {
	const float elastic = beam.spring * (length - beam.rest);
	const float excess = std::fabs(elastic) - beam.deform;

	if (excess <= 0.0f)
		return;

	const float flow = beam.plastic * excess / beam.spring;
	const float rest = beam.rest + std::copysign(flow, elastic);

	beam.rest = std::max(rest, beam.original * MIN_REST_SHARE);
	beam.deform += (1.0f - beam.plastic) * excess;
}