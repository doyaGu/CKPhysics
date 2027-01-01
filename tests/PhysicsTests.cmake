ckbb_tests_enabled(Physics _module_tests_enabled)
if (TARGET Physics AND TARGET CK2 AND NOT CK_LIB)
    add_executable(physics_trace EXCLUDE_FROM_ALL tests/PhysicsHostTest.cpp)
    target_compile_features(physics_trace PRIVATE cxx_std_17)
    target_link_libraries(physics_trace PRIVATE CK2 VxMath)
    target_include_directories(physics_trace PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "$<TARGET_PROPERTY:Physics,INCLUDE_DIRECTORIES>")
    target_compile_definitions(physics_trace PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS "$<TARGET_PROPERTY:Physics,COMPILE_DEFINITIONS>")
    set_target_properties(physics_trace PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

    add_executable(physics_behaviors EXCLUDE_FROM_ALL tests/PhysicsBehaviorTest.cpp)
    target_compile_features(physics_behaviors PRIVATE cxx_std_17)
    target_link_libraries(physics_behaviors PRIVATE CK2 VxMath)
    target_include_directories(physics_behaviors PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "$<TARGET_PROPERTY:Physics,INCLUDE_DIRECTORIES>")
    target_compile_definitions(physics_behaviors PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS "$<TARGET_PROPERTY:Physics,COMPILE_DEFINITIONS>")
    set_target_properties(physics_behaviors PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

    add_executable(physics_manager EXCLUDE_FROM_ALL tests/PhysicsManagerTest.cpp)
    target_compile_features(physics_manager PRIVATE cxx_std_17)
    target_link_libraries(physics_manager PRIVATE CK2 VxMath)
    target_include_directories(physics_manager PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "$<TARGET_PROPERTY:Physics,INCLUDE_DIRECTORIES>")
    target_compile_definitions(physics_manager PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS "$<TARGET_PROPERTY:Physics,COMPILE_DEFINITIONS>")
    set_target_properties(physics_manager PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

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
        set_target_properties(physics_trace physics_behaviors physics_manager PROPERTIES EXCLUDE_FROM_ALL FALSE)
        add_dependencies(physics_trace Physics CK2_3D)
        add_dependencies(physics_behaviors Physics CK2_3D)
        add_dependencies(physics_manager Physics CK2_3D)
        add_test(NAME physics_manager COMMAND physics_manager $<TARGET_FILE:CK2_3D> $<TARGET_FILE:Physics>)
        add_test(NAME physics_car-lifetime COMMAND physics_trace $<TARGET_FILE:CK2_3D> $<TARGET_FILE:Physics> --car-lifetime)
        # AUTO leaves the arithmetic choice to each dependency.
        get_target_property(_math_dir VxMath SOURCE_DIR)
        get_target_property(_ivp_dir ivp_utility SOURCE_DIR)
        get_directory_property(_math DIRECTORY "${_math_dir}" DEFINITION VXMATH_ENABLE_X87_EMULATION)
        get_directory_property(_ivp DIRECTORY "${_ivp_dir}" DEFINITION IVP_X87_ARITHMETIC_VALUE)
        get_directory_property(_trans DIRECTORY "${_ivp_dir}" DEFINITION IVP_X87_ARITHMETIC_TRANSCENDENTAL_VALUE)
        if ("${_math}" STREQUAL "" OR "${_ivp}" STREQUAL "" OR "${_trans}" STREQUAL "")
            message(FATAL_ERROR "Cannot determine the arithmetic used by the Physics tests")
        endif ()
        set(_exact ON)
        if (NOT _math OR NOT _ivp OR NOT _trans)
            set(_exact OFF)
        endif ()
        if (NEMO_X87 STREQUAL "SOFT" AND NOT _exact)
            message(FATAL_ERROR "The SOFT configuration requires bitwise reference checks")
        endif ()
        message(STATUS "Physics bitwise reference checks: ${_exact}")
        set(_physics_test ${CMAKE_COMMAND}
                "-DEXACT=${_exact}"
                "-DHOST=$<TARGET_FILE:physics_trace>"
                "-DRENDER=$<TARGET_FILE:CK2_3D>"
                "-DPLUGIN=$<TARGET_FILE:Physics>")
        set(_physics_check "${CMAKE_CURRENT_SOURCE_DIR}/tests/CheckTrace.cmake")
        foreach (scenario default bounce varied collision car car-defaults car-varied car-ground car-contact)
            add_test(NAME physics_${scenario} COMMAND ${_physics_test}
                    "-DSCENARIO=${scenario}" -P "${_physics_check}")
        endforeach ()
        add_test(NAME physics_properties COMMAND physics_behaviors $<TARGET_FILE:CK2_3D> $<TARGET_FILE:Physics> --properties)
        add_test(NAME physics_behaviors COMMAND ${CMAKE_COMMAND}
                "-DEXACT=${_exact}"
                "-DHOST=$<TARGET_FILE:physics_behaviors>"
                "-DRENDER=$<TARGET_FILE:CK2_3D>"
                "-DPLUGIN=$<TARGET_FILE:Physics>"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/CheckBehaviors.cmake")
        set(PHYSICS_RACE_DIR "" CACHE PATH "Directory containing the ROMOUNT recording")
        if (PHYSICS_RACE_DIR)
            set_target_properties(physics_race PROPERTIES EXCLUDE_FROM_ALL FALSE)
            add_test(NAME physics_romount COMMAND ${CMAKE_COMMAND}
                    "-DEXACT=${_exact}"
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
