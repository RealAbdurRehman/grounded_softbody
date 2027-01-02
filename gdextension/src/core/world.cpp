#include "core/world.h"

#include "core/collision/body_contact/placement.h"

#include "core/common/constants.h"
#include "core/common/workers.h"

#include "core/forces/beams.h"

#include <algorithm>
#include <map>

namespace {
constexpr int MAX_STEPS = 400;
constexpr float NEAR_SLACK = 0.1f;

struct Box {
	double low[3];
	double high[3];

	float fastest = 0.0f;
};

// An object two bodies are touching
struct Shared {
	Vec3 velocity;
	Vec3 spin;
	Vec3 moved;

	Axes axes;
};

struct Held {
	Body *body;
	size_t shared;

	Vec3 start;
	bool leads;
};

struct Meeting {
	BodyContact *contact;

	Lattice *mine;
	Lattice *theirs;

	float radius;
};

Box box_of(const Lattice &lattice) {
	Box box;
	for (int axis = 0; axis < 3; axis++) {
		box.low[axis] = INFINITY;
		box.high[axis] = -INFINITY;
	}

	float fastest = 0.0f;
	for (size_t i = 0; i < lattice.position.size(); i++) {
		const Vec3 p = lattice.position[i];
		const double at[3] = {lattice.origin[0] + p.x, lattice.origin[1] + p.y,
		                      lattice.origin[2] + p.z};

		for (int axis = 0; axis < 3; axis++) {
			box.low[axis] = std::min(box.low[axis], at[axis]);
			box.high[axis] = std::max(box.high[axis], at[axis]);
		}

		fastest = std::max(fastest, dot(lattice.velocity[i], lattice.velocity[i]));
	}

	box.fastest = std::sqrt(fastest);

	return box;
}

bool overlap(const Box &a, const Box &b, double gap) {
	for (int axis = 0; axis < 3; axis++)
		if (a.low[axis] - gap > b.high[axis] || a.high[axis] + gap < b.low[axis])
			return false;

	return true;
}

// Finds bodies close enough to touch
std::vector<Meeting> meet(std::vector<Member> &members, float seconds) {
	std::vector<Box> boxes;
	for (const Member &member : members)
		boxes.push_back(box_of(*member.lattice));

	std::vector<Meeting> meetings;

	for (size_t i = 0; i < members.size(); i++) {
		Solver &solver = *members[i].solver;
		std::map<uint64_t, BodyContact> kept;

		for (size_t j = 0; j < members.size(); j++) {
			const uint64_t other = members[j].solver->id;
			if (other <= solver.id)
				continue;

			const float radius =
			    std::max(solver.colliders.radius, members[j].solver->colliders.radius);
			const float gap = radius + NEAR_SLACK + (boxes[i].fastest + boxes[j].fastest) * seconds;

			if (radius <= 0.0f || !overlap(boxes[i], boxes[j], gap))
				continue;

			BodyContact &contact = kept[other];
			contact = std::move(solver.touching[other]);

			meetings.push_back({&contact, members[i].lattice, members[j].lattice, radius});
		}

		solver.touching.swap(kept);
	}

	return meetings;
}

std::vector<std::vector<Held>> share(std::vector<Member> &members, std::vector<Shared> &shared) {
	std::map<int64_t, std::vector<std::pair<size_t, Body *>>> holders;
	for (size_t i = 0; i < members.size(); i++)
		for (Body &body : members[i].solver->bodies.list)
			holders[body.key].push_back({i, &body});

	std::vector<std::vector<Held>> held(members.size());

	for (const auto &[key, copies] : holders) {
		if (copies.size() < 2)
			continue;

		const Body &last = *copies.back().second;
		shared.push_back({last.velocity, last.spin, {}, last.axes});

		for (size_t i = 0; i < copies.size(); i++) {
			const auto &[member, body] = copies[i];
			const bool leads = i + 1 == copies.size();

			held[member].push_back({body, shared.size() - 1, body->position, leads});

			if (!leads)
				body->gravity = {};
		}
	}

	return held;
}

std::vector<std::vector<size_t>> units_of(const std::vector<std::vector<Held>> &held) {
	std::vector<size_t> unit(held.size());

	for (size_t i = 0; i < held.size(); i++) {
		unit[i] = i;

		for (const Held &mine : held[i])
			for (size_t j = 0; j < i; j++)
				for (const Held &theirs : held[j])
					if (theirs.shared == mine.shared)
						std::replace(unit.begin(), unit.begin() + i + 1, size_t{unit[i]},
						             size_t{unit[j]});
	}

	std::vector<std::vector<size_t>> units;

	for (size_t first = 0; first < held.size(); first++) {
		std::vector<size_t> grouped;

		for (size_t i = 0; i < held.size(); i++)
			if (unit[i] == first)
				grouped.push_back(i);

		if (!grouped.empty())
			units.push_back(grouped);
	}

	return units;
}

// One body has most of the beams
bool one_body_leads(const std::vector<Member> &members) {
	const Lattice *largest = members.front().lattice;
	size_t total = 0;

	for (const Member &member : members) {
		total += member.lattice->beams.size();

		if (member.lattice->beams.size() > largest->beams.size())
			largest = member.lattice;
	}

	return worth_splitting(*largest) && largest->beams.size() * 2 > total;
}

void load(const std::vector<Held> &held, const std::vector<Shared> &shared) {
	for (const Held &hold : held) {
		const Shared &crate = shared[hold.shared];

		hold.body->velocity = crate.velocity;
		hold.body->spin = crate.spin;

		hold.body->axes = crate.axes;
		hold.body->position = hold.start + crate.moved;
	}
}

void store(const std::vector<Held> &held, std::vector<Shared> &shared) {
	for (const Held &hold : held) {
		Shared &crate = shared[hold.shared];

		crate.velocity = hold.body->velocity;
		crate.spin = hold.body->spin;

		if (!hold.leads)
			continue;

		crate.axes = hold.body->axes;
		crate.moved = hold.body->position - hold.start;
	}
}

// Is something disturbing this body
bool stirred(const Solver &solver) {
	if (solver.grab.node >= 0)
		return true;

	return std::any_of(solver.bodies.list.begin(), solver.bodies.list.end(), [&](const Body &body) {
		const bool loose = body.inv_mass > 0.0f && !solver.asleep;
		const float limit = loose ? SLEEP_SPEED : 0.0f;

		return !body.fresh || length(body.velocity) > limit || length(body.spin) > limit;
	});
}

// Counts how long the body has lain still
void time_stillness(Solver &solver, const Box &box, double delta) {
	bool moved = stirred(solver) || box.fastest >= SLEEP_SPEED;

	for (int axis = 0; axis < 3; axis++)
		moved |= std::fabs(box.low[axis] - solver.rest_low[axis]) > SLEEP_CREEP ||
		         std::fabs(box.high[axis] - solver.rest_high[axis]) > SLEEP_CREEP;

	if (!moved) {
		solver.still += delta;

		return;
	}

	solver.still = 0.0;

	std::copy(box.low, box.low + 3, solver.rest_low);
	std::copy(box.high, box.high + 3, solver.rest_high);
}

// Are both bodies near the same object
bool share_a_body(const Solver &a, const Solver &b) {
	for (const Body &body : a.bodies.list)
		for (const Body &other : b.bodies.list)
			if (body.key == other.key && body.inv_mass > 0.0f && body.fresh && other.fresh)
				return true;

	return false;
}

// Close bodies sleep and wake together
std::vector<size_t> groups_of(const std::vector<Member> &members, const std::vector<Box> &boxes,
                              float seconds) {
	std::vector<size_t> group(members.size());

	for (size_t i = 0; i < members.size(); i++) {
		group[i] = i;

		for (size_t j = 0; j < i; j++) {
			const Solver &mine = *members[i].solver;
			const Solver &theirs = *members[j].solver;

			const float radius = std::max(mine.colliders.radius, theirs.colliders.radius);
			const float gap = radius + NEAR_SLACK + (boxes[i].fastest + boxes[j].fastest) * seconds;

			if (overlap(boxes[i], boxes[j], gap) || share_a_body(mine, theirs))
				std::replace(group.begin(), group.begin() + i + 1, size_t{group[i]},
				             size_t{group[j]});
		}
	}

	return group;
}
} // namespace

void place_new(std::vector<Member> &members) {
	const auto placed = [](const Member &member) { return member.solver->placed; };
	if (std::all_of(members.begin(), members.end(), placed))
		return;

	std::vector<const Lattice *> there;
	std::vector<Member> fresh;

	for (const Member &member : members) {
		if (member.solver->exploded)
			continue;

		const std::vector<uint8_t> &fixed = member.lattice->fixed;
		const bool held = std::find(fixed.begin(), fixed.end(), 1) != fixed.end();

		if (member.solver->placed || held) {
			member.solver->placed = true;
			there.push_back(member.lattice);
		} else
			fresh.push_back(member);
	}

	std::sort(fresh.begin(), fresh.end(),
	          [](const Member &a, const Member &b) { return a.solver->id < b.solver->id; });

	for (const Member &member : fresh) {
		move_clear(*member.lattice, there, member.solver->colliders.radius);

		member.solver->placed = true;
		there.push_back(member.lattice);
	}
}

void skip_sleeping(std::vector<Member> &members, double delta) {
	members.erase(std::remove_if(members.begin(), members.end(),
	                             [](const Member &member) { return member.solver->exploded; }),
	              members.end());

	std::vector<Box> boxes;

	for (const Member &member : members) {
		boxes.push_back(box_of(*member.lattice));
		time_stillness(*member.solver, boxes.back(), delta);
	}

	const std::vector<size_t> group = groups_of(members, boxes, static_cast<float>(delta));

	for (size_t i = 0; i < members.size(); i++) {
		Solver &solver = *members[i].solver;
		const size_t size = std::count(group.begin(), group.end(), group[i]);

		if (solver.asleep && solver.company != size)
			solver.still = 0.0;
	}

	for (size_t i = 0; i < members.size(); i++) {
		Solver &solver = *members[i].solver;
		bool sleeps = true;

		for (size_t j = 0; j < members.size(); j++)
			if (group[j] == group[i] && members[j].solver->still < SLEEP_AFTER)
				sleeps = false;

		if (sleeps && !solver.asleep) {
			std::fill(members[i].lattice->velocity.begin(), members[i].lattice->velocity.end(),
			          Vec3{});
			solver.company = std::count(group.begin(), group.end(), group[i]);
		}

		solver.asleep = sleeps;

		if (sleeps)
			solver.bodies.begin(*members[i].lattice, 0.0f);
	}

	members.erase(std::remove_if(members.begin(), members.end(),
	                             [](const Member &member) { return member.solver->asleep; }),
	              members.end());
}

int advance_together(std::vector<Member> &members, double delta) {
	members.erase(std::remove_if(members.begin(), members.end(),
	                             [](const Member &member) { return member.solver->exploded; }),
	              members.end());

	if (members.empty() || delta <= 0.0)
		return 0;

	place_new(members);

	double pending = members[0].solver->pending + delta;

	int steps = static_cast<int>(pending / STEP + 1e-6);
	pending -= steps * STEP;

	steps = std::min(steps, MAX_STEPS);

	for (const Member &member : members) {
		member.solver->pending = pending;
		member.solver->start(*member.lattice, steps * DT);
	}

	std::vector<Shared> shared;
	const std::vector<std::vector<Held>> held = share(members, shared);

	const std::vector<Meeting> meetings = meet(members, steps * DT);

	const std::vector<std::vector<size_t>> units = units_of(held);
	const int count = static_cast<int>(units.size());

	const std::function<void(int)> press = [&](int unit) {
		for (const size_t i : units[unit]) {
			load(held[i], shared);
			members[i].solver->press(*members[i].lattice);
			store(held[i], shared);
		}
	};

	const std::function<void(int)> move = [&](int unit) {
		for (const size_t i : units[unit]) {
			load(held[i], shared);
			members[i].solver->move(*members[i].lattice);
			store(held[i], shared);
		}
	};

	const bool split = one_body_leads(members);

	const auto every = [&](const std::function<void(int)> &job) {
		if (split)
			for (int unit = 0; unit < count; unit++)
				job(unit);
		else
			workers.run(count, job);
	};

	if (split || count > 1)
		workers.wake();

	if (meetings.empty()) {
		every([&](int unit) {
			for (int step = 0; step < steps; step++) {
				press(unit);
				move(unit);
			}
		});
	} else {
		for (int step = 0; step < steps; step++) {
			every(press);

			for (const Meeting &meeting : meetings)
				meeting.contact->resolve(*meeting.mine, *meeting.theirs, meeting.radius);

			every(move);
		}
	}

	workers.rest();

	for (const Member &member : members)
		member.solver->finish(*member.lattice);

	return steps;
}
