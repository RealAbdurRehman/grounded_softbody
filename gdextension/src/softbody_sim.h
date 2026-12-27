#pragma once

#include <godot_cpp/classes/ref_counted.hpp>

using namespace godot;

class SoftBodySim : public RefCounted {
	GDCLASS(SoftBodySim, RefCounted)

  protected:
	static void _bind_methods();

  public:
	void hello() const;
};
