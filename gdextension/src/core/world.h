#pragma once

#include "core/lattice.h"
#include "core/solver.h"

#include <vector>

struct Member {
	Solver *solver;
	Lattice *lattice;
};

// Steps every body at the same time
int advance_together(std::vector<Member> &members, double delta);