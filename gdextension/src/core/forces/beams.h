#pragma once

#include "core/lattice.h"

bool worth_splitting(const Lattice &lattice);
void apply_beam_forces(Lattice &lattice, bool can_snap);
void fade_peaks(Lattice &lattice, float keep);
