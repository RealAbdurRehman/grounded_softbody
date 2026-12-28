#include "core/integration/integrator.h"

#include "core/common/constants.h"

void integrate(Lattice &lattice, const Floor &floor) {
	const float floor_y = static_cast<float>(floor.height - lattice.origin[1]);

	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		Vec3 v = lattice.velocity[i] + lattice.force[i] * (DT * lattice.inv_mass[i]);
		v.y -= GRAVITY * DT;

		v = floor_contact(v, floor_y - lattice.position[i].y, floor.friction);

		lattice.velocity[i] = v;
		lattice.position[i] = lattice.position[i] + v * DT;
		lattice.force[i] = {};
	}
}