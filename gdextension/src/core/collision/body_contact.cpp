#include "core/collision/body_contact.h"

#include "core/collision/closest.h"
#include "core/collision/contact.h"

#include "core/common/constants.h"

#include <algorithm>
#include <tuple>

namespace {
constexpr int PASSES = 2;

auto key(const int32_t (&mine)[2], const int32_t (&theirs)[2]) {
	return std::make_tuple(mine[0], mine[1], theirs[0], theirs[1]);
}
} // namespace

void BodyContact::resolve(Lattice &mine, Lattice &theirs, float radius) {
	tick++;

	const bool first = on_mine.resolve(theirs, mine, radius);
	const bool second = on_theirs.resolve(mine, theirs, radius);

	if (!first || !second)
		return;

	const Vec3 shift = {static_cast<float>(theirs.origin[0] - mine.origin[0]),
	                    static_cast<float>(theirs.origin[1] - mine.origin[1]),
	                    static_cast<float>(theirs.origin[2] - mine.origin[2])};

	if (on_mine.relisted || on_theirs.relisted)
		list(mine, theirs, shift, radius);

	const int32_t offset = static_cast<int32_t>(mine.position.size());
	hot.clear();

	const int32_t count = static_cast<int32_t>(crosses.size());
	for (int32_t i = 0; i < count; i++) {
		Cross &pair = crosses[i];

		const int32_t a = pair.mine[0];
		const int32_t b = pair.mine[1];

		const int32_t c = offset + pair.theirs[0];
		const int32_t d = offset + pair.theirs[1];

		const float ahead = std::max(on_mine.ahead_of(a), on_mine.ahead_of(b)) +
		                    std::max(on_mine.ahead_of(c), on_mine.ahead_of(d));
		if (ahead < pair.wake)
			continue;

		if (touch(mine, theirs, shift, pair)) {
			hot.push_back(i);
			pair.wake = 0.0f;
		} else
			pair.wake += std::max(on_mine.travel_of(a), on_mine.travel_of(b)) +
			             std::max(on_mine.travel_of(c), on_mine.travel_of(d));
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (const int32_t i : hot)
			touch(mine, theirs, shift, crosses[i]);
}

void BodyContact::list(const Lattice &mine, const Lattice &theirs, Vec3 shift, float radius) {
	const float margin = std::max(on_mine.margin, on_theirs.margin);
	const float reach = radius + margin;

	const auto overlap = [reach](Vec3 low, Vec3 high, Vec3 other_low, Vec3 other_high) {
		return low.x - reach <= other_high.x && high.x + reach >= other_low.x &&
		       low.y - reach <= other_high.y && high.y + reach >= other_low.y &&
		       low.z - reach <= other_high.z && high.z + reach >= other_low.z;
	};

	const auto bounds = [](const Lattice &lattice, Vec3 moved, Vec3 &low, Vec3 &high) {
		low = {INFINITY, INFINITY, INFINITY};
		high = low * -1.0f;

		for (const Vec3 &p : lattice.position) {
			low = {std::min(low.x, p.x + moved.x), std::min(low.y, p.y + moved.y),
			       std::min(low.z, p.z + moved.z)};
			high = {std::max(high.x, p.x + moved.x), std::max(high.y, p.y + moved.y),
			        std::max(high.z, p.z + moved.z)};
		}
	};

	const auto edges_of = [&](const Lattice &lattice, Vec3 moved, std::vector<Rim> &rims,
	                          std::vector<Edge> &edges, Vec3 other_low, Vec3 other_high) {
		if (rims.size() != lattice.triangles.size() * 3) {
			rims.clear();

			for (size_t i = 0; i < lattice.triangles.size(); i++) {
				const Triangle &triangle = lattice.triangles[i];
				const int32_t corners[3] = {triangle.a, triangle.b, triangle.c};

				for (int side = 0; side < 3; side++) {
					const int32_t one = corners[side];
					const int32_t two = corners[(side + 1) % 3];

					rims.push_back(
					    {std::min(one, two), std::max(one, two), static_cast<int32_t>(i), side});
				}
			}

			std::sort(rims.begin(), rims.end(), [](const Rim &x, const Rim &y) {
				return std::tie(x.a, x.b) < std::tie(y.a, y.b);
			});
		}

		edges.clear();

		for (const Rim &rim : rims) {
			const Triangle &triangle = lattice.triangles[rim.triangle];

			if (is_torn(triangle, lattice.beams))
				continue;

			if (!edges.empty() && edges.back().a == rim.a && edges.back().b == rim.b) {
				edges.back().shortest = std::min(edges.back().shortest, triangle.shortest);

				continue;
			}

			edges.push_back({rim.a, rim.b, triangle.edges[rim.side], triangle.shortest, {}, {}});
		}

		for (Edge &edge : edges) {
			const Vec3 a = lattice.position[edge.a] + moved;
			const Vec3 b = lattice.position[edge.b] + moved;

			edge.low = {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
			edge.high = {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
		}

		edges.erase(std::remove_if(edges.begin(), edges.end(),
		                           [&](const Edge &edge) {
			                           return !overlap(edge.low, edge.high, other_low, other_high);
		                           }),
		            edges.end());
	};

	Vec3 my_low;
	Vec3 my_high;
	bounds(mine, {}, my_low, my_high);

	Vec3 their_low;
	Vec3 their_high;
	bounds(theirs, shift, their_low, their_high);

	edges_of(mine, {}, my_rims, my_edges, their_low, their_high);
	edges_of(theirs, shift, their_rims, their_edges, my_low, my_high);

	const Vec3 span = their_high - their_low;
	const int axis = span.x > span.y ? (span.x > span.z ? 0 : 2) : (span.y > span.z ? 1 : 2);

	const auto at = [axis](Vec3 p) { return axis == 0 ? p.x : axis == 1 ? p.y : p.z; };

	float longest = 0.0f;
	for (const Edge &edge : their_edges)
		longest = std::max(longest, at(edge.high) - at(edge.low));

	std::sort(their_edges.begin(), their_edges.end(),
	          [&](const Edge &x, const Edge &y) { return at(x.low) < at(y.low); });

	recent.clear();
	for (const Cross &pair : crosses)
		if (pair.seen >= tick - 1)
			recent.push_back(pair);

	const auto order = [](const Cross &x, const Cross &y) {
		return key(x.mine, x.theirs) < key(y.mine, y.theirs);
	};

	std::sort(recent.begin(), recent.end(), order);
	crosses.clear();

	for (const Edge &edge : my_edges) {
		const Vec3 from = mine.position[edge.a];
		const Vec3 along = mine.position[edge.b] - from;

		auto next =
		    std::lower_bound(their_edges.begin(), their_edges.end(), at(edge.low) - reach - longest,
			                 [&](const Edge &other, float value) { return at(other.low) < value; });

		for (; next != their_edges.end() && at(next->low) - reach <= at(edge.high); next++) {
			const Edge &other = *next;

			if (!overlap(edge.low, edge.high, other.low, other.high))
				continue;

			const float thickness =
			    std::min(radius, 0.5f * std::min(edge.shortest, other.shortest));

			const Vec3 start = theirs.position[other.a] + shift;
			const Vec3 span = theirs.position[other.b] + shift - start;

			if (line_gap(from, along, start, span) >= thickness + margin)
				continue;

			Cross pair = {{edge.a, edge.b},
			              {other.a, other.b},
			              {edge.beam, other.beam},
			              thickness,
			              0.0f,
			              0,
			              {}};

			const auto found = std::lower_bound(recent.begin(), recent.end(), pair, order);
			if (found != recent.end() && !order(pair, *found)) {
				pair.seen = found->seen;
				pair.side = found->side;
			}

			crosses.push_back(pair);
		}
	}
}

bool BodyContact::touch(Lattice &mine, Lattice &theirs, Vec3 shift, Cross &pair) const {
	pair.wake = INFINITY;

	if ((pair.beam[0] >= 0 && mine.beams[pair.beam[0]].broken) ||
	    (pair.beam[1] >= 0 && theirs.beams[pair.beam[1]].broken))
		return false;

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
		const Vec3 across = cross(along, span);
		const float size = length(across);

		const float line =
		    size > MIN_LENGTH * MIN_LENGTH ? std::fabs(dot(from - start, across)) / size : 0.0f;

		pair.wake = std::max(0.0f, line - pair.thickness);
		pair.seen = 0;

		return false;
	}

	const Vec3 offset = from + along * s - (start + span * t);
	const float apart = length(offset);
	pair.wake = std::max(0.0f, apart - pair.thickness);

	const Vec3 relative = mine.velocity[a] * (1.0f - s) + mine.velocity[b] * s -
	                      (theirs.velocity[c] * (1.0f - t) + theirs.velocity[d] * t);

	if (apart >= pair.thickness + length(relative) * DT) {
		pair.seen = 0;

		return false;
	}

	Vec3 normal;
	if (apart > MIN_LENGTH)
		normal = offset * (1.0f / apart);
	else {
		const Vec3 across = cross(along, span);
		normal = across * ((dot(across, relative) > 0.0f ? -1.0f : 1.0f) / length(across));
	}

	float distance = apart;
	if (pair.seen >= tick - 1 && dot(normal, pair.side) < 0.0f) {
		normal = normal * -1.0f;
		distance = -distance;
	}

	pair.side = normal;
	pair.seen = tick;

	float depth = pair.thickness - distance;
	if (depth > 0.0f)
		depth *= BODY_RECOVER;

	if (!(dot(relative, normal) < std::min(depth / DT, BODY_PUSH_SPEED)))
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

	Vec3 after = relative;
	contact(after, normal, depth, Grip{}.scaled(rough), BODY_PUSH_SPEED);

	const Vec3 impulse = (after - relative) * (1.0f / give);

	mine.velocity[a] = mine.velocity[a] + impulse * ((1.0f - s) * a_m);
	mine.velocity[b] = mine.velocity[b] + impulse * (s * b_m);

	theirs.velocity[c] = theirs.velocity[c] - impulse * ((1.0f - t) * c_m);
	theirs.velocity[d] = theirs.velocity[d] - impulse * (t * d_m);

	return true;
}