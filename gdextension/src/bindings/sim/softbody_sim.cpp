#include "bindings/sim/softbody_sim.h"
#include "bindings/common/convert.h"

#include "core/common/constants.h"
#include "core/common/workers.h"

#include "core/forces/beams.h"
#include "core/world.h"

#include <algorithm>

namespace {
std::vector<SoftBodySim *> sims_left;
std::vector<Member> members_left;

double delta_left = 0.0;

bool started = false;

bool near_a_crate(const Member &member) {
	const std::vector<Body> &bodies = member.solver->bodies.list;

	return std::any_of(bodies.begin(), bodies.end(),
	                   [](const Body &body) { return body.fresh && body.inv_mass > 0.0f; });
}
} // namespace

SoftBodySim::~SoftBodySim() {
	if (std::find(sims_left.begin(), sims_left.end(), this) != sims_left.end())
		finish_step();
}

void SoftBodySim::finish_step() {
	if (sims_left.empty())
		return;

	if (started)
		workers.wait();
	else
		::advance_together(members_left, delta_left);

	for (SoftBodySim *sim : sims_left) {
		sim->stepping = false;

		fade_peaks(sim->lattice, sim->fade_later);
		sim->fade_later = 1.0f;
	}

	sims_left.clear();
	started = false;
}

void SoftBodySim::start_step() {
	if (sims_left.empty() || started)
		return;

	for (SoftBodySim *sim : sims_left) {
		sim->shown = sim->lattice;
		sim->shown_grab = sim->solver.grab.node;
		sim->shown_exploded = sim->solver.exploded;

		sim->stepping = true;
	}

	started = true;
	workers.start([] { ::advance_together(members_left, delta_left); });
}

const Lattice &SoftBodySim::seen() const {
	return stepping ? shown : lattice;
}

int SoftBodySim::add_node(Vector3 p_position, float p_mass) {
	finish_step();

	ERR_FAIL_COND_V_MSG(p_mass <= 0.0f, -1, "Node mass must be above zero.");

	return lattice.add_node(p_position.x, p_position.y, p_position.z, p_mass);
}

int SoftBodySim::add_beam(int p_a, int p_b, float p_spring, float p_damp) {
	finish_step();

	ERR_FAIL_INDEX_V(p_a, lattice.position.size(), -1);
	ERR_FAIL_INDEX_V(p_b, lattice.position.size(), -1);
	ERR_FAIL_COND_V_MSG(p_a == p_b, -1, "A beam needs two different nodes.");

	return lattice.add_beam(p_a, p_b, p_spring, p_damp);
}

int SoftBodySim::add_triangle(int p_a, int p_b, int p_c) {
	finish_step();

	ERR_FAIL_INDEX_V(p_a, lattice.position.size(), -1);
	ERR_FAIL_INDEX_V(p_b, lattice.position.size(), -1);
	ERR_FAIL_INDEX_V(p_c, lattice.position.size(), -1);
	ERR_FAIL_COND_V_MSG(p_a == p_b || p_b == p_c || p_c == p_a, -1,
	                    "A triangle needs three different nodes.");

	return lattice.add_triangle(p_a, p_b, p_c);
}

void SoftBodySim::set_beam_limits(int p_beam, float p_deform, float p_strength, float p_plastic) {
	finish_step();

	ERR_FAIL_INDEX(p_beam, lattice.beams.size());
	ERR_FAIL_COND_MSG(p_deform <= 0.0f || p_strength <= 0.0f, "Beam limits must be above zero.");
	ERR_FAIL_COND_MSG(p_plastic < 0.0f || p_plastic > 1.0f, "Plastic must be from 0 to 1.");

	Beam &beam = lattice.beams[p_beam];
	beam.deform = p_deform;
	beam.squash_limit = p_deform;
	beam.stretch_limit = p_deform;
	beam.strength = p_strength;

	beam.plastic = p_plastic;
}

void SoftBodySim::set_beam_type(int p_beam, BeamType p_type, float p_reach) {
	finish_step();

	ERR_FAIL_INDEX(p_beam, lattice.beams.size());
	ERR_FAIL_INDEX(p_type, BEAM_ROPE + 1);
	ERR_FAIL_COND_MSG(p_reach < 0.0f, "Reach can't be below zero.");

	Beam &beam = lattice.beams[p_beam];
	beam.type = p_type;
	beam.reach = p_reach;
}

void SoftBodySim::set_beam_length(int p_beam, float p_length) {
	finish_step();

	ERR_FAIL_INDEX(p_beam, lattice.beams.size());
	ERR_FAIL_COND_MSG(p_length <= 0.0f, "Beam length must be above zero.");

	solver.still = 0.0;

	Beam &beam = lattice.beams[p_beam];
	beam.rest = p_length;
	beam.original = p_length;
}

void SoftBodySim::set_beam_damp_cutoff(int p_beam, float p_hz) {
	finish_step();

	ERR_FAIL_INDEX(p_beam, lattice.beams.size());
	ERR_FAIL_COND_MSG(p_hz < 0.0f, "Damp cutoff can't be below zero.");

	Beam &beam = lattice.beams[p_beam];
	beam.damp_blend = p_hz > 0.0f ? 1.0f - std::exp(-TAU * p_hz * DT) : 1.0f;
	beam.damp_speed = 0.0f;
}

void SoftBodySim::set_beam_break_group(int p_beam, const StringName &p_group, bool p_only_follows) {
	finish_step();

	ERR_FAIL_INDEX(p_beam, lattice.beams.size());

	int32_t id = 0;
	if (!p_group.is_empty()) {
		if (!break_ids.has(p_group))
			break_ids.insert(p_group, break_ids.size() + 1);

		id = break_ids[p_group];
	}

	lattice.beams[p_beam].break_group = p_only_follows ? -id : id;
}

void SoftBodySim::add_to_node_group(const StringName &p_group, int p_node) {
	ERR_FAIL_INDEX(p_node, lattice.position.size());
	ERR_FAIL_COND_MSG(p_group.is_empty(), "A group needs a name.");

	PackedInt32Array &group = node_groups[p_group];
	if (!group.has(p_node))
		group.push_back(p_node);
}

void SoftBodySim::add_to_beam_group(const StringName &p_group, int p_beam) {
	ERR_FAIL_INDEX(p_beam, lattice.beams.size());
	ERR_FAIL_COND_MSG(p_group.is_empty(), "A group needs a name.");

	PackedInt32Array &group = beam_groups[p_group];
	if (!group.has(p_beam))
		group.push_back(p_beam);
}

PackedInt32Array SoftBodySim::get_node_group(const StringName &p_group) const {
	const PackedInt32Array *group = node_groups.getptr(p_group);

	return group ? *group : PackedInt32Array();
}

PackedInt32Array SoftBodySim::get_beam_group(const StringName &p_group) const {
	const PackedInt32Array *group = beam_groups.getptr(p_group);

	return group ? *group : PackedInt32Array();
}

void SoftBodySim::set_node_grip(int p_node, float p_grip) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.position.size());
	ERR_FAIL_COND_MSG(p_grip < 0.0f, "Node grip can't be below zero.");

	lattice.grip[p_node] = p_grip;
}

void SoftBodySim::set_node_coefs(int p_node, float p_surface, float p_volume) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.position.size());
	ERR_FAIL_COND_MSG(p_surface < 0.0f || p_volume < 0.0f, "Node values can't be below zero.");

	lattice.surface[p_node] = p_surface;
	lattice.volume[p_node] = p_volume;
}

void SoftBodySim::set_air_drag(float p_coefficient) {
	finish_step();

	ERR_FAIL_COND_MSG(p_coefficient < 0.0f, "Air drag can't be below zero.");

	solver.air_drag.coefficient = p_coefficient;
}

void SoftBodySim::set_node_fixed(int p_node, bool p_fixed) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.position.size());

	solver.still = 0.0;

	lattice.fixed[p_node] = p_fixed;
}

void SoftBodySim::set_node_ignores_ground(int p_node, bool p_ignores) {
	finish_step();

	ERR_FAIL_INDEX(p_node, lattice.position.size());

	solver.still = 0.0;

	lattice.no_ground[p_node] = p_ignores;
	lattice.piece_of.clear();
}

int SoftBodySim::advance(double p_delta) {
	finish_step();

	return solver.advance(lattice, p_delta);
}

void SoftBodySim::advance_together(const TypedArray<SoftBodySim> &p_sims, double p_delta) {
	finish_step();

	std::vector<SoftBodySim *> sims;
	std::vector<Member> members;

	for (int i = 0; i < p_sims.size(); i++) {
		SoftBodySim *sim = Object::cast_to<SoftBodySim>(p_sims[i]);
		ERR_CONTINUE_MSG(sim == nullptr, "Not a soft body.");

		const auto same = [sim](const Member &member) { return member.solver == &sim->solver; };
		if (std::none_of(members.begin(), members.end(), same)) {
			members.push_back({&sim->solver, &sim->lattice});
			sims.push_back(sim);
		}
	}

	place_new(members);
	skip_sleeping(members, p_delta);

	const auto asleep = [](const SoftBodySim *sim) { return sim->solver.asleep; };
	sims.erase(std::remove_if(sims.begin(), sims.end(), asleep), sims.end());

	if (!workers.can_run_alongside() || std::any_of(members.begin(), members.end(), near_a_crate)) {
		::advance_together(members, p_delta);

		return;
	}

	sims_left = std::move(sims);
	members_left = std::move(members);
	delta_left = p_delta;
}
