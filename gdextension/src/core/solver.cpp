#include "core/solver.h"

#include "core/checks/stability.h"
#include "core/common/constants.h"

#include "core/forces/beams.h"
#include "core/integration/integrator.h"

#include <algorithm>

namespace {
constexpr int MAX_STEPS = 400;
} // namespace

int Solver::advance(Lattice &lattice, double delta) {
	if (exploded || delta <= 0.0)
		return 0;

	pending += delta;

	int steps = static_cast<int>(pending / STEP + 1e-6);
	pending -= steps * STEP;

	steps = std::min(steps, MAX_STEPS);
	colliders.gather(lattice, floor, steps * DT);
	bodies.begin(lattice, steps * DT);
	skin.gather(lattice, colliders, bodies, steps * DT);

	for (int i = 0; i < steps; i++)
		step(lattice);

	exploded = has_blown_up(lattice);
	lattice.recentre();

	return steps;
}

void Solver::step(Lattice &lattice) {
	apply_beam_forces(lattice, grab.piece.empty());

	grab.apply(lattice, floor);
	soft_ground.push(lattice, colliders);
	accelerate(lattice);
	soft_ground.slow(lattice);
	bodies.accelerate();

	self_collision.resolve(lattice, colliders.radius);
	skin.push(lattice);
	integrate(lattice, floor, colliders, bodies);
	bodies.move();
}