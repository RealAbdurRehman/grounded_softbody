#include "softbody_sim.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

void SoftBodySim::_bind_methods() {
	ClassDB::bind_method(D_METHOD("hello"), &SoftBodySim::hello);
}

void SoftBodySim::hello() const {
	UtilityFunctions::print("Hello from C++");
}
