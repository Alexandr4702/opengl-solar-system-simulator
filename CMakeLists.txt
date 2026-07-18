cmake_minimum_required(VERSION 3.16)

project(Qt-opengl-phys-enige LANGUAGES CXX)

set(CMAKE_AUTOMOC ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)
find_package(OpenGL REQUIRED)

find_path(ASSIMP_INCLUDE_DIR assimp/Importer.hpp REQUIRED)
find_library(ASSIMP_LIBRARY NAMES assimp REQUIRED)
find_path(BULLET_INCLUDE_DIR LinearMath/btConvexHullComputer.h
    PATH_SUFFIXES bullet REQUIRED)
find_library(LINEAR_MATH_LIBRARY NAMES LinearMath REQUIRED)

set(PROJECT_SOURCES
        main.cpp
        mainwindow.cpp
        glsimulation.cpp
        body.cpp
        camera.cpp
        ShadowMapTech.cpp
)

add_library(simulation_core STATIC
    world.cpp
    collision/collision_pipeline.cpp
    collision/simple_collision.cpp
    world.h
    simulation_types.h
    collision/collision_types.h
    collision/surface_description.h
    collision/mesh_cooking.h
    collision/collision_detector.h
    collision/collision_shape.h
    collision/broad_phase.h
    collision/collision_pipeline.h
    collision/simple_collision.h
)
set_target_properties(simulation_core PROPERTIES AUTOMOC OFF)
target_include_directories(simulation_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/eigen
)
target_include_directories(simulation_core PRIVATE ${ASSIMP_INCLUDE_DIR})
target_include_directories(simulation_core PRIVATE ${BULLET_INCLUDE_DIR})
target_link_libraries(simulation_core PUBLIC ${ASSIMP_LIBRARY} ${LINEAR_MATH_LIBRARY})

add_executable(Qt-opengl-phys-enige
    ${PROJECT_SOURCES}
)

add_custom_target(copy_resources ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/resources
            ${CMAKE_CURRENT_BINARY_DIR}/resources
    COMMENT "Copying runtime resources"
)
add_dependencies(Qt-opengl-phys-enige copy_resources)

target_include_directories(Qt-opengl-phys-enige PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/eigen
    ${ASSIMP_INCLUDE_DIR}
)

target_compile_definitions(Qt-opengl-phys-enige PRIVATE
    SOLAR_SYSTEM_RESOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND
   CMAKE_SYSTEM_PROCESSOR MATCHES "AMD64|amd64|x86_64")
    # Eigen's alignment and ABI depend on the enabled SIMD instruction set.
    # Keep the flags public because BodyState crosses the simulation_core ABI.
    target_compile_options(simulation_core PUBLIC
        $<$<CONFIG:Release>:-mavx2;-mfma>
    )
endif()

target_link_libraries(Qt-opengl-phys-enige
    PRIVATE
        Qt6::Widgets
        Qt6::OpenGL
        Qt6::OpenGLWidgets
        OpenGL::GL
        ${ASSIMP_LIBRARY}
        simulation_core
)

include(CTest)
if(BUILD_TESTING)
    add_executable(simulation_core_tests tests/simulation_core_tests.cpp)
    set_target_properties(simulation_core_tests PROPERTIES AUTOMOC OFF)
    target_link_libraries(simulation_core_tests PRIVATE simulation_core)
    target_compile_definitions(simulation_core_tests PRIVATE
        TEST_RESOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
    )
    add_test(NAME simulation_core_tests COMMAND simulation_core_tests)
endif()
