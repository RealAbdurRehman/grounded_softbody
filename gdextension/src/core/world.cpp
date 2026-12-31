#include "core/world.h"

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
} // namespace

int advance_together(std::vector<Member> &members, double delta) {
	members.erase(std::remove_if(members.begin(), members.end(),
	                             [](const Member &member) { return member.solver->exploded; }),
	              members.end());

	if (members.empty() || delta <= 0.0)
		return 0;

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