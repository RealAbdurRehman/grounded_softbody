#pragma once

#include "core/collision/contact.h"
#include "core/collision/shapes.h"

#include "core/common/vec3.h"

#include "core/lattice.h"

#include <stdint.h>
#include <vector>

// Which way a body is turned
struct Axes {
	Vec3 x = {1.0f, 0.0f, 0.0f};
	Vec3 y = {0.0f, 1.0f, 0.0f};
	Vec3 z = {0.0f, 0.0f, 1.0f};

	Vec3 out(Vec3 v) const {
		return x * v.x + y * v.y + z * v.z;
	}

	Vec3 in(Vec3 v) const {
		return {dot(x, v), dot(y, v), dot(z, v)};
	}
};

// Where ground or a wall holds a body
struct Support {
	Vec3 arm;
	Vec3 normal;
	Vec3 velocity;
};

// Copy of a jolt body and moved every step
struct Body {
	int64_t key;
	bool fresh = true;

	double centre[3] = {0.0, 0.0, 0.0};
	Vec3 position;

	Axes axes;
	Axes inertia;

	Vec3 velocity;
	Vec3 spin;
	Vec3 gravity;

	float inv_mass = 0.0f;
	float reach = 0.0f;

	Grip grip;

	Vec3 impulse;
	Vec3 twist;

	std::vector<Shape> shapes;
	std::vector<Support> supports;

	Vec3 turn(Vec3 v) const;
	Vec3 give(Vec3 arm, Vec3 pushed) const;

	void settle(int passes); // Lets the ground push the body back
};

template <class Relative, class Give, class Apply>
// Push again after the ground has pushed back
void push_held(Body *held, Vec3 normal, float target, const Grip &grip, const Relative &relative,
               const Give &give, const Apply &apply) {
	const int rounds = held && !held->supports.empty() ? HELD_ROUNDS : 1;

	Vec3 given;

	for (int round = 0; round < rounds; round++) {
		const Vec3 without = relative() - give(given);

		Vec3 total;
		if (dot(without, normal) < target)
			total = impulse_for(without, normal, target, grip, give);

		const Vec3 impulse = total - given;
		given = total;

		apply(impulse);

		if (rounds == 1)
			return;

		held->settle(1);

		const Vec3 change = give(impulse);
		if (round > 0 && dot(change, change) < HELD_DONE * HELD_DONE)
			return;
	}
}

// Nearby bodies the node can push
struct Bodies {
	std::vector<Body> list;
	float tick = 0.0f;

	Body *find(int64_t key);
	void add_shape(Body &body, const Shape &shape);

	void begin(const Lattice &lattice, float seconds);
	void accelerate();

	void push(Vec3 &v, Vec3 position, float inv_mass, float radius, float scale);
	void move();
};
