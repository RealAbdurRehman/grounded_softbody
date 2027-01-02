#pragma once

#include "core/lattice.h"

#include <vector>

// Slides a new body out of others
void move_clear(Lattice &body, const std::vector<const Lattice *> &others, float gap);
