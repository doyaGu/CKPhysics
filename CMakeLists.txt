set(PHYSICS_IVP_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ivp/upstream" CACHE PATH "Ipion IVP source directory")
include(ivp/PhysicsIVP.cmake)

set(PHYSICS_IVP_LIBRARIES ivp_controller ivp_compact_builder ivp_physics ivp_collision)
if (CMAKE_LINK_GROUP_USING_RESCAN_SUPPORTED)
    set(PHYSICS_IVP_LIBRARIES
            "$<LINK_GROUP:RESCAN,ivp_controller,ivp_compact_builder,ivp_physics,ivp_surface_manager,ivp_utility,ivp_collision>"
    )
endif ()

aux_source_directory("${CMAKE_CURRENT_SOURCE_DIR}/Behaviors" PHYSICS_BEHAVIOR_SOURCES)
set(PHYSICS_SOURCES
        Physics.cpp
        CKPhysicsManager.cpp
        CKPhysicsManager.h
        Convert.h
        PhysicsObject.cpp
        PhysicsVehicle.cpp
        PhysicsVehicle.h
        PhysicsCarSystem.cpp
        PhysicsRayCar.cpp
        PhysicsRayCar.h
        PhysicsCarSystem.h
        ${PHYSICS_IVP_SOURCES}
        PhysicsContactListener.cpp
        ${PHYSICS_BEHAVIOR_SOURCES}
)

ckbb_add_module(Physics
        SOURCES ${PHYSICS_SOURCES}
        LINKS ${PHYSICS_IVP_LIBRARIES}
)
foreach (target Physics PhysicsStatic)
    if (TARGET ${target})
        target_compile_definitions(${target} PRIVATE
                PHYSICS_STABLE_ENTITY_ORDER=1
        )
        ivp_enable_numerical_ipo(${target})
    endif ()
endforeach ()

include(tests/PhysicsTests.cmake)
