#pragma once

#include <cstdint>

// Damped spring between two nodes
struct Beam {
	int32_t a;
	int32_t b;

	float rest;   // Natural length
	float spring; // Stiffness
	float damp;

	float peak = 0.0f; // Strongest recent force
};