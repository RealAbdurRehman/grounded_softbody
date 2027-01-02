#include "bindings/draw/node_buffer.h"

#include "bindings/common/convert.h"
#include "bindings/draw/instance.h"

using namespace godot;

PackedFloat32Array node_buffer(const Lattice &lattice, float radius, Color color, int grabbed,
                               Color grabbed_color) {
	const int count = lattice.position.size();

	PackedFloat32Array buffer;
	buffer.resize(count * INSTANCE_FLOATS);

	float *out = buffer.ptrw();

	const Vector3 x = Vector3(radius, 0.0f, 0.0f);
	const Vector3 y = Vector3(0.0f, radius, 0.0f);
	const Vector3 z = Vector3(0.0f, 0.0f, radius);

	for (int i = 0; i < count; i++)
		write_instance(out + i * INSTANCE_FLOATS, x, y, z, world_position(lattice, i),
		               i == grabbed ? grabbed_color : color);

	return buffer;
}
