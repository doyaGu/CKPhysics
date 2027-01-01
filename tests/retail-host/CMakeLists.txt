cmake_minimum_required(VERSION 3.25)
project(PhysicsRetail LANGUAGES C CXX)
if(NOT WIN32 OR NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
  message(FATAL_ERROR "Virtools 2.1 needs MSVC Win32")
endif()
set(SDK "" CACHE PATH "Virtools 2.1 SDK")
get_filename_component(module "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(PHYSICS_IVP_SOURCE_DIR "${module}/ivp/upstream" CACHE PATH "Ipion IVP source directory")
get_filename_component(math "${module}/../../VxMath" ABSOLUTE)
set(IVP_BUILD_TESTS OFF CACHE BOOL "")
include("${module}/ivp/PhysicsIVP.cmake")
include("${math}/cmake/VxScalar.cmake")
vx_add_scalar_arithmetic(physics_scalar)
aux_source_directory("${module}/Behaviors" PHYSICS_BEHAVIOR_SOURCES)
add_library(Physics SHARED
        "${module}/Physics.cpp"
        "${module}/CKPhysicsManager.cpp"
        "${module}/PhysicsContactListener.cpp"
        "${module}/PhysicsObject.cpp"
        "${module}/PhysicsVehicle.cpp"
        "${module}/PhysicsCarSystem.cpp"
        "${module}/PhysicsRayCar.cpp"
        ${PHYSICS_BEHAVIOR_SOURCES}
)
target_include_directories(Physics PRIVATE "${SDK}/Include" "${module}")
target_link_libraries(Physics PRIVATE "${SDK}/Lib/CK2.lib" "${SDK}/Lib/VxMath.lib" ivp_controller ivp_compact_builder ivp_physics ivp_collision physics_scalar)
target_compile_definitions(Physics PRIVATE NOMINMAX WIN32 _WINDOWS _CRT_SECURE_NO_WARNINGS PHYSICS_STABLE_ENTITY_ORDER=1)
ivp_enable_numerical_ipo(Physics)
add_executable(physics_catalog ../PhysicsCatalogTest.cpp)
target_include_directories(physics_catalog PRIVATE "${SDK}/Include")
target_link_libraries(physics_catalog PRIVATE "${SDK}/Lib/CK2.lib" "${SDK}/Lib/VxMath.lib")
target_compile_definitions(physics_catalog PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
add_executable(physics_trace ../PhysicsHostTest.cpp)
target_include_directories(physics_trace PRIVATE "${SDK}/Include")
target_link_libraries(physics_trace PRIVATE "${SDK}/Lib/CK2.lib" "${SDK}/Lib/VxMath.lib")
target_compile_definitions(physics_trace PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
