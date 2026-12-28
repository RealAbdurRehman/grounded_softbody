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

	float original = 0.0f;     // Original length
	float deform = INFINITY;   // Force that bends beam
	float strength = INFINITY; // Force that snaps beam

	float plastic = 1.0f; // Share of a bend that stays
	bool broken = false;
};