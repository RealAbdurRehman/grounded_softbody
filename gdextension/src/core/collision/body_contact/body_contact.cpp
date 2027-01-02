#include "core/collision/body_contact/body_contact.h"

#include "core/common/constants.h"
#include "core/common/workers.h"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace {
constexpr int PASSES = 2;
constexpr int PARTS = 12;
constexpr int SPIN_STEPS = 32;

constexpr float SKIN = 0.05f; // Extra distance for listing pairs
constexpr float ROOM = 0.1f;
constexpr float SPARE = 0.5f * SKIN;

constexpr float LOOK_STEPS = 8.0f; // How far ahead fast bodies look
constexpr float MAX_MARGIN = 0.5f;

constexpr float MAX_SPIN = 1000.0f;
} // namespace

void BodyContact::resolve(Lattice &mine, Lattice &theirs, float radius) {
	if (radius <= 0.0f || mine.triangles.empty() || theirs.triangles.empty())
		return;

	own = &mine == &theirs;
	tick++;

	const Vec3 shift = {static_cast<float>(theirs.origin[0] - mine.origin[0]),
	                    static_cast<float>(theirs.origin[1] - mine.origin[1]),
	                    static_cast<float>(theirs.origin[2] - mine.origin[2])};

	const bool regroup = my_patches.stale(mine) || (!own && their_patches.stale(theirs));

	if (!regroup && slack > 0.0f && quiet(mine, theirs, shift))
		return;

	const int32_t steps = std::max(tick - checked, 1);

	stretch = static_cast<float>(steps) / std::max(checked_over, 1);

	checked_over = steps;
	checked = tick;

	wound = turn * static_cast<float>(steps);

	mine.list_ends();
	theirs.list_ends();

	if (regroup) {
		keep();
		my_patches.cut(mine);

		if (!own)
			their_patches.cut(theirs);
	}

	if (own && (regroup || tick - spun_at >= SPIN_STEPS) && mine.piece_nodes.size() > 0)
		measure_spin(mine);

	bool outgrown = my_patches.follow(mine, {}, turn, wound, stretch);

	if (!own)
		outgrown = their_patches.follow(theirs, shift, turn, wound, stretch) || outgrown;

	if (regroup || outgrown)
		pair_up(radius);

	relist(mine, theirs, shift, radius);

	push_nodes(theirs, mine, shift, &Near::on_mine, 0, radius);

	if (!own)
		push_nodes(mine, theirs, shift * -1.0f, &Near::on_theirs, 1, radius);

	push_edges(mine, theirs, shift);
	set_slack();
}

const Patches &BodyContact::other() const {
	return own ? my_patches : their_patches;
}

bool BodyContact::quiet(const Lattice &mine, const Lattice &theirs, Vec3 shift) const {
	const Vec3 since = turn * static_cast<float>(tick - checked);

	Patches::Motion a;
	if (!my_patches.drift(mine, since, turn, a))
		return false;

	if (own)
		return 2.0f * a.spread + (length(since) + length(turn)) * my_patches.span < slack;

	Patches::Motion b;
	if (length(shift - their_patches.slid) > 0.0f || !their_patches.drift(theirs, since, turn, b))
		return false;

	return a.spread + b.spread + length(a.moved - b.moved) + length(a.coming - b.coming) < slack;
}

void BodyContact::measure_spin(const Lattice &mine) {
	spun_at = tick;

	const Vec3 spin =
	    mine.solid_of(mine.piece_nodes.data(), static_cast<int>(mine.piece_nodes.size())).spin;

	turn = length(spin) < MAX_SPIN ? spin * DT : Vec3{};
}

void BodyContact::keep() {
	const auto live = [this](auto &to, const auto &from) {
		for (const auto &found : from)
			if (found.seen >= tick - 1)
				to.push_back(found);
	};

	for (const Near &pair : near) {
		live(old_on_mine, pair.on_mine);
		live(old_on_theirs, pair.on_theirs);
		live(old_edges, pair.edges);
	}

	near.clear();
}

void BodyContact::pair_up(float radius) {
	const Vec3 extra = {ROOM, ROOM, ROOM};

	for (Patches *body : {&my_patches, &their_patches})
		for (Patches::Patch &patch : body->all) {
			const Vec3 lead = patch.next_coming * LOOK_STEPS;

			patch.room = {patch.now.low - extra + lowest_of(lead, {}),
			              patch.now.high + extra + highest_of(lead, {})};
		}

	std::vector<Near> found;
	found.reserve(near.size());

	size_t old = 0;

	const int32_t mine = static_cast<int32_t>(my_patches.all.size());
	const int32_t theirs = static_cast<int32_t>(other().all.size());

	for (int32_t i = 0; i < mine; i++) {
		const Patches::Box &room = my_patches.all[i].room;

		for (int32_t j = own ? i : 0; j < theirs; j++) {
			if (!room.overlaps(other().all[j].room, radius + SKIN))
				continue;

			while (old < near.size() && std::tie(near[old].mine, near[old].theirs) < std::tie(i, j))
				old++;

			if (old < near.size() && near[old].mine == i && near[old].theirs == j)
				found.push_back(std::move(near[old]));
			else {
				found.emplace_back();
				found.back().mine = i;
				found.back().theirs = j;
			}
		}
	}

	near.swap(found);
}

void BodyContact::relist(const Lattice &mine, const Lattice &theirs, Vec3 shift, float radius) {
	const float turned = length(turn);

	due.clear();

	const int32_t count = static_cast<int32_t>(near.size());
	for (int32_t k = 0; k < count; k++) {
		Near &pair = near[k];

		const Patches::Patch &a = my_patches.all[pair.mine];
		const Patches::Patch &b = other().all[pair.theirs];

		const Vec3 apart = a.middle - b.middle;
		const float near_by = radius + std::max(pair.margin, SKIN);

		pair.travel += length(a.moved - b.moved - cross(wound, apart)) + a.moved_spread +
		               b.moved_spread + length(wound) * near_by;
		pair.next = length(a.coming - b.coming - cross(turn, apart)) + a.coming_spread +
		            b.coming_spread + turned * near_by;

		if (pair.travel - pair.listed + pair.next >= pair.margin - spare)
			due.push_back(k);
	}

	const auto some = [&](size_t first, size_t last) {
		for (size_t i = first; i < last; i++)
			list(near[due[i]], mine, theirs, shift, radius);
	};

	if (due.size() >= PARTS && workers.idle())
		workers.run(PARTS, [&](int part) {
			some(due.size() * part / PARTS, due.size() * (part + 1) / PARTS);
		});
	else
		some(0, due.size());

	old_on_mine.clear();
	old_on_theirs.clear();

	old_edges.clear();
}

void BodyContact::list(Near &pair, const Lattice &mine, const Lattice &theirs, Vec3 shift,
                       float radius) const {
	const Patches::Patch &a = my_patches.all[pair.mine];
	const Patches::Patch &b = other().all[pair.theirs];

	float margin = std::clamp(LOOK_STEPS * pair.next, SKIN, MAX_MARGIN);

	const float between = a.now.apart_by(b.now);
	const bool clear = between >= radius + margin;

	if (clear)
		margin = between - radius;

	pair.margin = margin;
	pair.listed = pair.travel;
	std::fill(pair.wake, pair.wake + 3, 0.0f);

	std::vector<NodePair> before_mine;
	std::vector<NodePair> before_theirs;

	std::vector<EdgePair> before_edges;

	before_mine.swap(pair.on_mine);
	before_theirs.swap(pair.on_theirs);

	before_edges.swap(pair.edges);

	if (clear)
		return;

	const PatchSide one = {my_patches, a, mine, {}};
	const PatchSide two = {other(), b, theirs, shift};
	const Search search = {radius, margin, pair.travel, tick, own};

	find_node_pairs(two, one, search, before_mine, old_on_mine, pair.on_mine);

	if (!own)
		find_node_pairs(one, two, search, before_theirs, old_on_theirs, pair.on_theirs);
	else if (pair.mine != pair.theirs)
		find_node_pairs(one, two, search, before_mine, old_on_mine, pair.on_mine);

	find_edge_pairs(one, two, search, pair.mine == pair.theirs, before_edges, old_edges,
	                pair.edges);
}

void BodyContact::push_nodes(Lattice &nodes, Lattice &faces, Vec3 offset,
                             std::vector<NodePair> Near::*close, int which, float radius) {
	hot.clear();

	const int32_t count = static_cast<int32_t>(near.size());
	for (int32_t k = 0; k < count; k++) {
		Near &pair = near[k];

		const float by = pair.travel + pair.next;
		if (by < pair.wake[which])
			continue;

		std::vector<NodePair> &found = pair.*close;
		float soonest = INFINITY;

		for (size_t i = 0; i < found.size(); i++) {
			NodePair &node = found[i];

			if (by >= node.wake) {
				Vec3 given;

				if (push_node(nodes, faces, offset, node, given, radius, pair.next, tick)) {
					hot.push_back({k, static_cast<int32_t>(i), given});
					node.wake = 0.0f;
				} else
					node.wake += pair.travel;
			}

			soonest = std::min(soonest, node.wake);
		}

		pair.wake[which] = soonest;
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (Touch &touch : hot)
			push_node(nodes, faces, offset, (near[touch.near].*close)[touch.index], touch.given,
			          radius, INFINITY, tick);
}

void BodyContact::push_edges(Lattice &mine, Lattice &theirs, Vec3 shift) {
	const Patches &their_side = other();

	hot.clear();

	const int32_t count = static_cast<int32_t>(near.size());
	for (int32_t k = 0; k < count; k++) {
		Near &pair = near[k];

		const float by = pair.travel + pair.next;
		if (by < pair.wake[2])
			continue;

		float soonest = INFINITY;

		for (size_t i = 0; i < pair.edges.size(); i++) {
			EdgePair &found = pair.edges[i];

			if (by >= found.wake) {
				Vec3 given;

				if (push_edge(mine, theirs, shift, found, given, my_patches, their_side, tick)) {
					hot.push_back({k, static_cast<int32_t>(i), given});
					found.wake = 0.0f;
				} else
					found.wake += pair.travel;
			}

			soonest = std::min(soonest, found.wake);
		}

		pair.wake[2] = soonest;
	}

	for (int pass = 1; pass < PASSES; pass++)
		for (Touch &touch : hot)
			push_edge(mine, theirs, shift, near[touch.near].edges[touch.index], touch.given,
			          my_patches, their_side, tick);
}

void BodyContact::set_slack() {
	float unused = SKIN;
	float clear = SKIN;

	for (const Near &pair : near) {
		const float soonest = std::min({pair.wake[0], own ? INFINITY : pair.wake[1], pair.wake[2]});

		unused = std::min(unused, pair.margin - (pair.travel - pair.listed));
		clear = std::min(clear, soonest - pair.travel);
	}

	slack = std::min(unused, clear);
	spare = std::clamp(clear, 0.0f, SPARE);
}
