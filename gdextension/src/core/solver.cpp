#include "core/solver.h"

#include "core/checks/stability.h"
#include "core/common/constants.h"

#include "core/forces/beams.h"
#include "core/integration/integrator.h"
#include "core/world.h"

uint64_t Solver::next_id() {
	static uint64_t made = 0;

	return ++made;
}

int Solver::advance(Lattice &lattice, double delta) {
	std::vector<Member> alone = {{this, &lattice}};

	return advance_together(alone, delta);
}

void Solver::start(Lattice &lattice, float seconds) {
	lattice.find_pieces();
	colliders.gather(lattice, seconds);
	bodies.begin(lattice, seconds);
	skin.gather(lattice, colliders, bodies, seconds);
}

void Solver::press(Lattice &lattice) {
	apply_beam_forces(lattice, grab.piece.empty());
	air_drag.apply(lattice);

	grab.apply(lattice, colliders);
	soft_ground.push(lattice, colliders);
	accelerate(lattice);
	soft_ground.slow(lattice);
	bodies.accelerate();

	self_contact.resolve(lattice, lattice, colliders.radius);
	skin.push(lattice);
}

void Solver::move(Lattice &lattice) {
	integrate(lattice, colliders, bodies);
	bodies.move();
}

void Solver::finish(Lattice &lattice) {
	exploded = has_blown_up(lattice);
	lattice.recentre();
}
