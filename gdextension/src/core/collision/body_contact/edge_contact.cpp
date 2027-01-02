#include "core/collision/body_contact/edge_contact.h"
#include "core/collision/body_contact/sides.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {
struct Line {
	int32_t index;

	int32_t a;
	int32_t b;

	float shortest;
	Patches::Box box;
};

bool line_of(const PatchSide &side, int32_t index, const Patches::Box &to, float near_by,
             Line &line) {
	const Patches::Edge &edge = side.body.edges[index];

	const Vec3 p = side.lattice.position[edge.a] + side.at;
	const Vec3 q = side.lattice.position[edge.b] + side.at;

	line = {index, edge.a, edge.b, INFINITY, {lowest_of(p, q), highest_of(p, q)}};

	if (!line.box.overlaps(to, near_by))
		return false;

	for (int32_t k = edge.first; k < edge.first + edge.count; k++) {
		const Patches::Rim &rim = side.body.rims[k];
		const Triangle &triangle = side.lattice.triangles[rim.triangle];

		if (!is_torn(triangle, side.lattice.beams))
			line.shortest = std::min(line.shortest, triangle.shortest);
	}

	return line.shortest < INFINITY;
}
} // namespace

void find_edge_pairs(const PatchSide &mine, const PatchSide &theirs, const Search &search,
                     bool same_patch, const std::vector<EdgePair> &before,
                     const std::vector<EdgePair> &kept, std::vector<EdgePair> &found) {
	const float near_by = search.radius + search.margin;

	std::vector<Line> lines;

	for (int32_t i = theirs.patch.edges.first; i < theirs.patch.edges.last; i++) {
		Line line;

		if (line_of(theirs, i, mine.patch.now, near_by, line))
			lines.push_back(line);
	}

	for (int32_t i = mine.patch.edges.first; i < mine.patch.edges.last && !lines.empty(); i++) {
		Line edge;

		if (!line_of(mine, i, theirs.patch.now, near_by, edge))
			continue;

		const Vec3 from = mine.lattice.position[edge.a];
		const Vec3 along = mine.lattice.position[edge.b] - from;

		for (const Line &next : lines) {
			if (search.own && ((same_patch && next.index <= edge.index) || edge.a == next.a ||
			                   edge.a == next.b || edge.b == next.a || edge.b == next.b))
				continue;

			if (!edge.box.overlaps(next.box, near_by))
				continue;

			const float thickness =
			    std::min(search.radius, 0.5f * std::min(edge.shortest, next.shortest));

			const Vec3 start = theirs.lattice.position[next.a] + theirs.at;
			const Vec3 span = theirs.lattice.position[next.b] + theirs.at - start;

			const float gap = line_gap(from, along, start, span);
			if (gap >= thickness + search.margin)
				continue;

			EdgePair fresh = {{edge.a, edge.b},
			                  {next.a, next.b},
			                  {edge.index, next.index},
			                  thickness,
			                  search.travel + std::max(0.0f, gap - thickness),
			                  0,
			                  {}};

			for (const std::vector<EdgePair> *had : {&before, &kept})
				for (const EdgePair &was : *had) {
					if (was.seen < search.tick - 1)
						continue;

					const bool same =
					    was.mine[0] == fresh.mine[0] && was.mine[1] == fresh.mine[1] &&
					    was.theirs[0] == fresh.theirs[0] && was.theirs[1] == fresh.theirs[1];

					const bool swapped = search.own && was.mine[0] == fresh.theirs[0] &&
					                     was.mine[1] == fresh.theirs[1] &&
					                     was.theirs[0] == fresh.mine[0] &&
					                     was.theirs[1] == fresh.mine[1];

					if (same || swapped) {
						fresh.seen = was.seen;
						fresh.side = same ? was.side : was.side * -1.0f;
					}
				}

			found.push_back(fresh);
		}
	}
}

bool push_edge(Lattice &mine, Lattice &theirs, Vec3 shift, EdgePair &pair, Vec3 &given,
               const Patches &my_patches, const Patches &their_patches, int32_t tick) {
	pair.wake = INFINITY;

	const int32_t a = pair.mine[0];
	const int32_t b = pair.mine[1];

	const int32_t c = pair.theirs[0];
	const int32_t d = pair.theirs[1];

	const Vec3 from = mine.position[a];
	const Vec3 along = mine.position[b] - from;

	const Vec3 start = theirs.position[c] + shift;
	const Vec3 span = theirs.position[d] + shift - start;

	float s = 0.0f;
	float t = 0.0f;
	if (!closest_inside(from, along, start, span, s, t)) {
		pair.wake = std::max(0.0f, line_gap(from, along, start, span) - pair.thickness);
		pair.seen = 0;

		return false;
	}

	const Vec3 offset = from + along * s - (start + span * t);
	const float apart = length(offset);
	pair.wake = std::max(0.0f, apart - pair.thickness);

	const Vec3 relative = mine.velocity[a] * (1.0f - s) + mine.velocity[b] * s -
	                      (theirs.velocity[c] * (1.0f - t) + theirs.velocity[d] * t);

	const bool pushed = dot(given, given) > 0.0f;

	if (!pushed && apart >= pair.thickness + length(relative) * DT) {
		pair.seen = 0;

		return false;
	}

	if (!my_patches.whole(mine, pair.edge[0]) || !their_patches.whole(theirs, pair.edge[1])) {
		pair.wake = INFINITY;

		return false;
	}

	Vec3 normal;
	if (apart > MIN_LENGTH)
		normal = offset * (1.0f / apart);
	else {
		const Vec3 across = cross(along, span);
		normal = across * ((dot(across, relative) > 0.0f ? -1.0f : 1.0f) / length(across));
	}

	const bool known = pair.seen >= tick - 1 && dot(pair.side, pair.side) > 0.0f;

	const bool crossed = known ? dot(normal, pair.side) < 0.0f
	                           : &mine != &theirs && apart > MIN_LENGTH &&
	                                 edges_crossed(mine, theirs, shift, pair.mine, pair.theirs,
	                                               from + along * s, start + span * t, normal);

	float distance = apart;
	if (crossed) {
		normal = normal * -1.0f;
		distance = -distance;
	}

	pair.side = normal;
	pair.seen = tick;

	float depth = pair.thickness - distance;
	if (depth > 0.0f)
		depth *= BODY_RECOVER;

	if (!pushed && !(dot(relative, normal) < std::min(depth / DT, BODY_PUSH_SPEED)))
		return false;

	const bool my_wall = mine.fixed[a] && mine.fixed[b];
	const bool their_wall = theirs.fixed[c] && theirs.fixed[d];

	const float a_m = my_wall ? 0.0f : mine.inv_mass[a];
	const float b_m = my_wall ? 0.0f : mine.inv_mass[b];

	const float c_m = their_wall ? 0.0f : theirs.inv_mass[c];
	const float d_m = their_wall ? 0.0f : theirs.inv_mass[d];

	const float give =
	    (1.0f - s) * (1.0f - s) * a_m + s * s * b_m + (1.0f - t) * (1.0f - t) * c_m + t * t * d_m;
	if (give <= 0.0f)
		return false;

	const float rough = 0.5f * (mine.grip[a] * (1.0f - s) + mine.grip[b] * s +
	                            theirs.grip[c] * (1.0f - t) + theirs.grip[d] * t);

	const Vec3 without = relative - given * give;

	Vec3 after = without;
	contact(after, normal, depth, Grip{}.scaled(rough), BODY_KEPT_SPEED);

	const Vec3 total = (after - without) * (1.0f / give);
	const Vec3 impulse = total - given;

	given = total;

	mine.velocity[a] = mine.velocity[a] + impulse * ((1.0f - s) * a_m);
	mine.velocity[b] = mine.velocity[b] + impulse * (s * b_m);

	theirs.velocity[c] = theirs.velocity[c] - impulse * ((1.0f - t) * c_m);
	theirs.velocity[d] = theirs.velocity[d] - impulse * (t * d_m);

	const float extra = std::min(depth / DT, BODY_PUSH_SPEED) - std::max(dot(after, normal), 0.0f);

	if (extra > 0.0f) {
		const Vec3 move = normal * (extra * DT / give);

		mine.position[a] = mine.position[a] + move * ((1.0f - s) * a_m);
		mine.position[b] = mine.position[b] + move * (s * b_m);

		theirs.position[c] = theirs.position[c] - move * ((1.0f - t) * c_m);
		theirs.position[d] = theirs.position[d] - move * (t * d_m);
	}

	return true;
}
