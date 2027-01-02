#include "core/ground/soft_ground.h"
#include "core/ground/sunk.h"

#include "core/common/constants.h"

#include <algorithm>

namespace {
constexpr float FRONT_DRAG = 0.5f;

float kept(float speed, float thick, float behavior) {
	const float bend = 1.0f - behavior;

	if (std::fabs(bend) < 0.001f)
		return std::exp(-thick);

	const float left = std::pow(speed, bend) - bend * thick;
	if (left <= 0.0f)
		return 0.0f;

	return std::pow(left, 1.0f / bend) / speed;
}
} // namespace

void SoftGround::drag_skin(const Lattice &lattice) {
	for (size_t t = 0; t < lattice.triangles.size(); t++) {
		const Triangle &triangle = lattice.triangles[t];
		const Wetted &skin = wetted[t];

		const float share = total(skin.sunk);
		if (share <= 0.0f || !nodes[triangle.a].patch)
			continue;

		const Soft &soft = nodes[triangle.a].patch->shape->soft;
		const float size = length(skin.face);

		if (!soft.liquid() || size <= 0.0f)
			continue;

		const Vec3 v = (lattice.velocity[triangle.a] + lattice.velocity[triangle.b] +
		                lattice.velocity[triangle.c]) *
		               (1.0f / 3.0f);

		const float into = dot(skin.face, v) / size;
		if (into <= 0.0f)
			continue;

		const Vec3 drag = skin.face * (-FRONT_DRAG * soft.density * length(v) * into);

		const int32_t ids[3] = {triangle.a, triangle.b, triangle.c};
		const float corner[3] = {skin.sunk.x, skin.sunk.y, skin.sunk.z};

		for (int i = 0; i < 3; i++)
			nodes[ids[i]].drag = nodes[ids[i]].drag + drag * corner[i];
	}
}

void SoftGround::slow(Lattice &lattice) {
	if (!busy)
		return;

	drag_skin(lattice);

	for (size_t i = 0; i < nodes.size(); i++) {
		const Node &node = nodes[i];
		if (!node.patch)
			continue;

		const Soft &soft = node.patch->shape->soft;
		const Vec3 up = node.patch->shape->axis_y;
		const float step = DT * lattice.inv_mass[i];

		Vec3 &v = lattice.velocity[i];
		float speed = length(v);

		if (soft.liquid() && speed > 0.0f) {
			Vec3 drag = node.drag;
			if (!lattice.skinned[i])
				drag = v * (-FRONT_DRAG * soft.density * node.wet * speed);

			const float change = length(drag) * step;
			v = v + drag * (step / (1.0f + change / speed));

			speed = length(v);
		}

		if (speed > 0.0f && soft.consistency > 0.0f && node.wet > 0.0f) {
			const float keep = kept(speed, soft.consistency * node.wet * step, soft.behavior);

			const float rise = dot(v, up);
			float rising = keep;

			if (soft.anisotropy < 1.0f && rise > 0.0f) {
				const float share = speed / std::max(soft.adhesion, MIN_LENGTH);
				rising =
				    std::pow(keep, 1.0f - (1.0f - soft.anisotropy) * std::min(share * share, 1.0f));
			}

			v = (v - up * rise) * keep + up * (rise * rising);
		}

		if (node.lift <= 0.0f)
			continue;

		const float rise = dot(v, up);
		const Vec3 along = v - up * rise;

		const float slide = length(along);
		const Grip grip = node.patch->shape->grip.scaled(lattice.grip[i]);
		const float press = node.lift * step;

		float keep = 0.0f;
		if (slide > grip.still * press)
			keep = std::max(0.0f, 1.0f - grip.at(slide) * press / slide);

		v = along * keep + up * rise;
	}
}
