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

void place_new(std::vector<Member> &members);

// Leaves out sleeping bodies
void skip_sleeping(std::vector<Member> &members, double delta);
