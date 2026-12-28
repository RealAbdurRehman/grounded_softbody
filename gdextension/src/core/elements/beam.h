#pragma once

#include <cmath>
#include <cstdint>

// Damped spring between two nodes
struct Beam {
	int32_t a;
	int32_t b;

	float rest;   // Natural length
	float spring; // Stiffness
	float damp;

	float peak = 0.0f; // Strongest recent force

	float original = 0.0f;
	float deform = INFINITY;
	float strength = INFINITY;

	float plastic = 1.0f;
	bool broken = false;
};