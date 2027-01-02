#pragma once

// Settings for ground nodes sink into
struct Soft {
	float level = 0.0f; // How deep the hard ground is

	float density = 0.0f;     // How hard the ground pushes up
	float consistency = 0.0f; // How thick the ground is
	float behavior = 1.0f;

	float anisotropy = 1.0f; // Lower is easier. to pull out
	float adhesion = 3.0f;

	bool any() const {
		return level > 0.0f;
	}

	bool liquid() const {
		return behavior >= 1.0f;
	}
};
