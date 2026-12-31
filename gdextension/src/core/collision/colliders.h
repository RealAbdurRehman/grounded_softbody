#pragma once

#include "core/collision/floor.h"
#include "core/collision/shapes.h"
#include "core/lattice.h"

#include <vector>

struct Colliders {
	std::vector<Shape> shapes;
	float radius = 0.0f;

	void gather(const Lattice &lattice, const Floor &floor, float seconds);
	bool collide(Vec3 &v, Vec3 position, float scale) const;

	const Grip &ground_under(Vec3 position, const Grip &otherwise) const;

	bool busy() const {
		return !near.empty();
	}

	struct Near {
		const Shape *shape;
		Vec3 centre;
	};

	const std::vector<Near> &nearby() const {
		return near;
	}

	const std::vector<Near> &soft_nearby() const {
		return soft_near;
	}

  private:
	std::vector<Near> near;
	std::vector<Near> soft_near;
	std::vector<Near> painted;
};
