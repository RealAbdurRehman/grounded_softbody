#include "bindings/sim/softbody_sim.h"

#include "core/common/workers.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;

// Registers our class when Godot loads the library
static void initialize_softbody(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE)
		return;

	GDREGISTER_CLASS(SoftBodySim);
}

static void terminate_softbody(ModuleInitializationLevel p_level) {
	workers.stop();
}

// Entry point named in softbody.gdextension
extern "C" GDExtensionBool GDE_EXPORT softbody_library_init(
    GDExtensionInterfaceGetProcAddress p_get_proc_address, GDExtensionClassLibraryPtr p_library,
    GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_object(p_get_proc_address, p_library, r_initialization);

	init_object.register_initializer(initialize_softbody);
	init_object.register_terminator(terminate_softbody);

	init_object.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);

	return init_object.init();
}
