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

ckbb_tests_enabled(Physics _module_tests_enabled)
if (TARGET Physics AND TARGET CK2 AND NOT CK_LIB)
    add_executable(physics_trace EXCLUDE_FROM_ALL tests/PhysicsHostTest.cpp)
    target_compile_features(physics_trace PRIVATE cxx_std_17)
    target_link_libraries(physics_trace PRIVATE CK2 VxMath)
    target_compile_definitions(physics_trace PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    set_target_properties(physics_trace PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

    add_executable(physics_race EXCLUDE_FROM_ALL tests/PhysicsRaceTest.cpp)
    target_compile_features(physics_race PRIVATE cxx_std_17)
    target_link_libraries(physics_race PRIVATE CK2 VxMath)
    target_include_directories(physics_race PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "$<TARGET_PROPERTY:Physics,INCLUDE_DIRECTORIES>")
    target_compile_definitions(physics_race PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS "$<TARGET_PROPERTY:Physics,COMPILE_DEFINITIONS>")
    ckbb_configure_test_runtime(physics_race)
    add_dependencies(physics_race Physics)
    if (TARGET CK2_3D)
        add_dependencies(physics_race CK2_3D)
    endif ()

    if (_module_tests_enabled AND TARGET CK2_3D)
        set_target_properties(physics_trace PROPERTIES EXCLUDE_FROM_ALL FALSE)
        add_dependencies(physics_trace Physics CK2_3D)
        set(_physics_test ${CMAKE_COMMAND}
                "-DHOST=$<TARGET_FILE:physics_trace>"
                "-DRENDER=$<TARGET_FILE:CK2_3D>"
                "-DPLUGIN=$<TARGET_FILE:Physics>")
        set(_physics_check "${CMAKE_CURRENT_SOURCE_DIR}/tests/CheckTrace.cmake")
        foreach (scenario default bounce varied collision car car-defaults car-varied car-ground car-contact)
            add_test(NAME physics_${scenario} COMMAND ${_physics_test}
                    "-DSCENARIO=${scenario}" -P "${_physics_check}")
        endforeach ()
        set(PHYSICS_RACE_DIR "" CACHE PATH "Directory containing the ROMOUNT recording")
        if (PHYSICS_RACE_DIR)
            set_target_properties(physics_race PROPERTIES EXCLUDE_FROM_ALL FALSE)
            add_test(NAME physics_romount COMMAND ${CMAKE_COMMAND}
                    "-DHOST=$<TARGET_FILE:physics_race>"
                    "-DRENDER=$<TARGET_FILE:CK2_3D>"
                    "-DPLUGIN=$<TARGET_FILE:Physics>"
                    "-DRACE=${PHYSICS_RACE_DIR}"
                    -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/CheckRace.cmake")
        endif ()
        if (TARGET physics_RT)
            add_dependencies(physics_trace physics_RT)
            add_test(NAME physics_isolation COMMAND ${_physics_test}
                    -DSCENARIO=default "-DOTHER_PLUGIN=$<TARGET_FILE:physics_RT>" -P "${_physics_check}")
        endif ()
    endif ()
endif ()
