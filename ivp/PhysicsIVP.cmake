set(_physics_units
        ivp_compact_builder/ivp_rot_inertia_solver.cxx
        ivp_controller/ivp_controller_raycast_car.cxx
        ivp_intern/ivp_calc_next_psi_solver.cxx
        ivp_intern/ivp_friction.cxx
        ivp_intern/ivp_friction_gaps.cxx
        ivp_intern/ivp_mindist_friction.cxx
        ivp_physics/ivp_core.cxx
        ivp_physics/ivp_object.cxx
        ivp_physics/ivp_templates.cxx
        ivp_physics/ivp_solver_core_reaction.cxx
        ivp_controller/ivp_actuator.cxx
        ivp_controller/ivp_actuator_spring.cxx
        ivp_controller/ivp_car_system.cxx
        ivp_controller/ivp_constraint_car.cxx
        ivp_controller/ivp_controller_motion.cxx
        ivp_controller/ivp_car_wheel_physics.cxx
        ivp_utility/ivu_quat.cxx
)
set(PHYSICS_IVP_SOURCES)
if (TARGET ivp_physics)
    # Leave the existing archives untouched when physics_RT is also built.
    foreach (unit IN LISTS _physics_units)
        list(APPEND PHYSICS_IVP_SOURCES "${CMAKE_CURRENT_LIST_DIR}/${unit}")
    endforeach ()
    set_source_files_properties(${PHYSICS_IVP_SOURCES} PROPERTIES COMPILE_DEFINITIONS IVP_VERSION_SDK)
else ()
    set(IVP_INCLUDE_QHULL ON CACHE BOOL "Include the original convex hull builder" FORCE)
    set(IVP_REENTRANT_QHULL OFF CACHE BOOL "Use the original Ipion hull builder" FORCE)
    # This solver stores the time step and Z acceleration as floats, while
    # keeping X and Y accelerations wide through the velocity update.
    set(IVP_TEST_GYROSCOPIC_STEP_REFERENCE "-6.3665027618408203f,-0.05660331386092074,21.458578109741211f")
    add_subdirectory("${PHYSICS_IVP_SOURCE_DIR}" ivp)
    target_include_directories(ivp_controller BEFORE PRIVATE "${CMAKE_CURRENT_LIST_DIR}/ivp_controller")
    get_filename_component(_physics_dir "${PHYSICS_IVP_SOURCE_DIR}" ABSOLUTE)
    foreach (unit IN LISTS _physics_units)
        if (unit MATCHES "^ivp_controller/")
            set(_physics_target ivp_controller)
        elseif (unit MATCHES "^ivp_compact_builder/")
            set(_physics_target ivp_compact_builder)
        elseif (unit MATCHES "^ivp_utility/")
            set(_physics_target ivp_utility)
        else ()
            set(_physics_target ivp_physics)
        endif ()
        get_target_property(_physics_sources ${_physics_target} SOURCES)
        if (NOT "${_physics_dir}/${unit}" IN_LIST _physics_sources)
            message(FATAL_ERROR "Missing IVP source ${unit} in ${_physics_target}")
        endif ()
        list(REMOVE_ITEM _physics_sources "${_physics_dir}/${unit}")
        list(APPEND _physics_sources "${CMAKE_CURRENT_LIST_DIR}/${unit}")
        set_property(TARGET ${_physics_target} PROPERTY SOURCES "${_physics_sources}")
    endforeach ()
endif ()
include_directories(BEFORE "${CMAKE_CURRENT_LIST_DIR}/ivp_controller")
