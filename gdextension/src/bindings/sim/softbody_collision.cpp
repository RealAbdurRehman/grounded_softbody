#include "bindings/common/convert.h"

#include "bindings/sim/softbody_sim.h"

#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/convex_polygon_shape3d.hpp>
#include <godot_cpp/classes/cylinder_shape3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>

void SoftBodySim::set_node_radius(float p_radius) {
	ERR_FAIL_COND_MSG(p_radius < 0.0f, "Node radius can't be below zero.");

	solver.colliders.radius = p_radius;
}

void SoftBodySim::add_collider(const Ref<Shape3D> &p_shape, Transform3D p_transform) {
	ERR_FAIL_COND_MSG(p_shape.is_null(), "No shape to collide with.");

	const Basis basis = p_transform.basis;
	const Vector3 scale = basis.get_scale().abs();

	Shape shape;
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
		ERR_FAIL_MSG("Can't collide with " + p_shape->get_class() + ".");

	set_reach(shape);
	solver.colliders.shapes.push_back(shape);
}