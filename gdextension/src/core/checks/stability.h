#pragma once

#include "core/lattice.h"

float beam_stability(const Lattice &lattice); // >1 means too stiff
bool has_blown_up(const Lattice &lattice);    // Catches blow ups
