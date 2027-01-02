#include "bindings/common/convert.h"

#include "bindings/sim/softbody_sim.h"

#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>

void SoftBodySim::set_thickness(float p_thickness) {
	finish_step();

	ERR_FAIL_COND_MSG(p_thickness < 0.0f, "Thickness can't be below zero.");

	solver.colliders.radius = p_thickness;
}

namespace {
bool make_shape(const Ref<Shape3D> &p_shape, Transform3D p_transform, Shape &shape) {
	ERR_FAIL_COND_V_MSG(p_shape.is_null(), false, "No shape to collide with.");

	const Basis basis = p_transform.basis;
	const Vector3 scale = basis.get_scale().abs();

	shape.centre[0] = p_transform.origin.x;
	shape.centre[1] = p_transform.origin.y;
	shape.centre[2] = p_transform.origin.z;

	shape.axis_x = to_vec3(basis.get_column(0).normalized());
	shape.axis_y = to_vec3(basis.get_column(1).normalized());
	shape.axis_z = to_vec3(basis.get_column(2).normalized());

	if (const BoxShape3D *box = Object::cast_to<BoxShape3D>(p_shape.ptr())) {
		shape.type = SHAPE_BOX;
		shape.half = to_vec3(box->get_size() * 0.5f * scale);
	} else if (const SphereShape3D *sphere = Object::cast_to<SphereShape3D>(p_shape.ptr())) {
		shape.type = SHAPE_SPHERE;
		shape.half.x = sphere->get_radius() * scale.x;
	} else if (const CylinderShape3D *cylinder = Object::cast_to<CylinderShape3D>(p_shape.ptr())) {
		shape.type = SHAPE_CYLINDER;
		shape.half.x = cylinder->get_radius() * scale.x;
		shape.half.y = cylinder->get_height() * 0.5f * scale.y;
	} else if (const ConvexPolygonShape3D *hull =
	               Object::cast_to<ConvexPolygonShape3D>(p_shape.ptr())) {
		std::vector<Vec3> points;
		for (const Vector3 &point : hull->get_points())
			points.push_back(to_vec3(basis.xform(point)));

		set_hull(shape, points);
	} else
		ERR_FAIL_V_MSG(false, "Can't collide with " + p_shape->get_class() + ".");

	set_reach(shape);
	set_features(shape);

	return true;
}

Shape slice(Shape shape, float shift, float height) {
	shape.centre[0] += shape.axis_y.x * shift;
	shape.centre[1] += shape.axis_y.y * shift;
	shape.centre[2] += shape.axis_y.z * shift;

	shape.half.y = 0.5f * height;

	set_reach(shape);
	set_features(shape);

	return shape;
}
} // namespace

void SoftBodySim::add_collider(const Ref<Shape3D> &p_shape, Transform3D p_transform,
                               Vector4 p_grip) {
	finish_step();

	Shape shape;
	if (!make_shape(p_shape, p_transform, shape))
		return;

	shape.grip = to_grip(p_grip);
	shape.own_grip = p_grip.x >= 0.0f;

	solver.colliders.shapes.push_back(shape);
}

void SoftBodySim::add_soft_ground(const Ref<Shape3D> &p_shape, Transform3D p_transform,
                                  Vector4 p_grip, Vector4 p_fluid, Vector2 p_bed) {
	finish_step();

	Shape shape;
	if (!make_shape(p_shape, p_transform, shape))
		return;

	const Soft soft = {p_bed.x, p_fluid.x, p_fluid.y, p_fluid.z, p_fluid.w, p_bed.y};

	ERR_FAIL_COND_MSG(shape.type != SHAPE_BOX, "Soft ground needs a box.");
	ERR_FAIL_COND_MSG(soft.liquid() && shape.axis_y.y < 0.99f, "Liquid needs a level box.");

	shape.grip = to_grip(p_grip);
	shape.own_grip = true;

	const float height = 2.0f * shape.half.y;
	const float depth = std::min(soft.level, height);

	if (depth < height)
		solver.colliders.shapes.push_back(slice(shape, -0.5f * depth, height - depth));

	shape = slice(shape, 0.5f * (height - depth), depth);
	shape.soft = soft;

	solver.colliders.shapes.push_back(shape);
}

bool SoftBodySim::set_body(int64_t p_id, Transform3D p_transform, Vector3 p_centre,
                           float p_inv_mass, Basis p_inertia, Vector3 p_velocity, Vector3 p_spin,
                           Vector3 p_gravity, Vector4 p_grip) {
	finish_step();

	Body *body = solver.bodies.find(p_id);
	const bool added = body == nullptr;

	if (added) {
		solver.bodies.list.push_back({});

		body = &solver.bodies.list.back();
		body->key = p_id;

		solver.still = 0.0;
	}

	const Vector3 centre = p_transform.origin + p_centre;
	body->centre[0] = centre.x;
	body->centre[1] = centre.y;
	body->centre[2] = centre.z;

	body->axes = {to_vec3(p_transform.basis.get_column(0)),
	              to_vec3(p_transform.basis.get_column(1)),
	              to_vec3(p_transform.basis.get_column(2))};

	const auto own = [&](int column) {
		return body->axes.in(to_vec3(p_inertia.xform(p_transform.basis.get_column(column))));
	};

	body->inertia = {own(0), own(1), own(2)};

	body->velocity = to_vec3(p_velocity);
	body->spin = to_vec3(p_spin);
	body->gravity = to_vec3(p_gravity);

	body->inv_mass = p_inv_mass;
	body->grip = to_grip(p_grip);

	body->impulse = {};
	body->twist = {};

	body->supports.clear();
	body->fresh = true;

	return added;
}

void SoftBodySim::add_body_shape(int64_t p_id, const Ref<Shape3D> &p_shape,
                                 Transform3D p_transform) {
	finish_step();

	Body *body = solver.bodies.find(p_id);
	ERR_FAIL_NULL_MSG(body, "No body with that id.");

	Shape shape;
	if (make_shape(p_shape, p_transform, shape))
		solver.bodies.add_shape(*body, shape);
}

void SoftBodySim::add_body_support(int64_t p_id, Vector3 p_point, Vector3 p_normal,
                                   Vector3 p_velocity) {
	finish_step();

	Body *body = solver.bodies.find(p_id);
	ERR_FAIL_NULL_MSG(body, "No body with that id.");

	const Vec3 arm = {static_cast<float>(p_point.x - body->centre[0]),
	                  static_cast<float>(p_point.y - body->centre[1]),
	                  static_cast<float>(p_point.z - body->centre[2])};

	body->supports.push_back({arm, to_vec3(p_normal), to_vec3(p_velocity)});
}

Vector3 SoftBodySim::get_body_impulse(int64_t p_id) {
	const Body *body = stepping ? nullptr : solver.bodies.find(p_id);

	return body ? to_vector3(body->impulse) : Vector3();
}

Vector3 SoftBodySim::get_body_twist(int64_t p_id) {
	const Body *body = stepping ? nullptr : solver.bodies.find(p_id);

	return body ? to_vector3(body->twist) : Vector3();
}
