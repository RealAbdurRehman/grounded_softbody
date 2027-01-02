#include "core/integration/integrator.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
Vec3 rolling_resistance(Vec3 v, Vec3 position, const Piece &piece) {
	if (piece.brake <= 0.0f)
		return v;

	return v - (piece.slide + cross(piece.spin, position - piece.centre)) * piece.brake;
}

// Sets floor drag for each piece
void measure_pieces(Lattice &lattice) {
	for (Piece &piece : lattice.pieces) {
		const float loss = ROLLING * (piece.push / (piece.mass * ROLL_STEPS));

		piece.push = 0.0f;
		piece.brake = 0.0f;

		if (loss <= 0.0f)
			continue;

		const Solid solid = lattice.solid_of(&lattice.piece_nodes[piece.first], piece.size);
		const Vec3 slide = {solid.drift.x, 0.0f, solid.drift.z};

		const float speed = std::sqrt(dot(slide, slide) + solid.turning / solid.mass);
		if (speed > ROLL_SPEED || solid.moving <= 0.0f)
			continue;

		// Less drag when parts are swinging
		const float as_one = solid.mass * dot(solid.drift, solid.drift) + solid.turning;
		const float together = std::min(1.0f, as_one / solid.moving);

		piece.brake = std::min(1.0f, loss * together / std::max(speed, FADE_SPEED));

		piece.centre = solid.centre;
		piece.slide = slide;
		piece.spin = solid.spin;
	}
}
} // namespace

void accelerate(Lattice &lattice) {
	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		if (lattice.fixed[i]) {
			lattice.velocity[i] = {};
			lattice.force[i] = {};

			continue;
		}

		Vec3 v = lattice.velocity[i] + lattice.force[i] * (DT * lattice.inv_mass[i]);
		v.y -= GRAVITY * DT;

		lattice.velocity[i] = v;
		lattice.force[i] = {};
	}
}

void integrate(Lattice &lattice, const Colliders &colliders, Bodies &bodies) {
	const size_t count = lattice.position.size();
	for (size_t i = 0; i < count; i++) {
		Piece &piece = lattice.pieces[lattice.piece_of[i]];
		const float own = lattice.grip[i];

		const Vec3 shifted = lattice.shifted[i];
		const bool shoved = dot(shifted, shifted) > 0.0f;

		// Go back to where contact found it
		if (shoved) {
			lattice.position[i] = lattice.position[i] - shifted;
			lattice.shifted[i] = {};
		}

		Vec3 v = lattice.fixed[i] ? Vec3{} : lattice.velocity[i];

		const Vec3 unpushed = v;

		if (!bodies.list.empty())
			bodies.push(v, lattice.position[i], lattice.give(i), colliders.radius, own);

		const bool on_body = dot(v - unpushed, v - unpushed) > 0.0f;

		if (lattice.fixed[i]) {
			lattice.velocity[i] = {};

			continue;
		}

		const float falling = v.y;

		bool held = false;
		if (colliders.busy() && !lattice.through_ground[i]) {
			Vec3 hit = v;
			held = colliders.collide(hit, lattice.position[i], own);

			v = hit;
		}

		if (held || (v.x == 0.0f && v.z == 0.0f))
			piece.push += (v.y - falling) / lattice.inv_mass[i];

		v = rolling_resistance(v, lattice.position[i], piece);

		lattice.velocity[i] = v;

		Vec3 travel = v;

		if (shoved && !on_body) {
			travel = v + shifted * (1.0f / DT);

			if (colliders.busy() && !lattice.through_ground[i])
				colliders.collide(travel, lattice.position[i], 0.0f);
		}

		lattice.position[i] = lattice.position[i] + travel * DT;
	}

	if (++lattice.unmeasured == ROLL_STEPS) {
		lattice.unmeasured = 0;

		measure_pieces(lattice);
	}
}
