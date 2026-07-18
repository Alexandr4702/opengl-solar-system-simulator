cmake_minimum_required(VERSION 3.16)

project(Qt-opengl-phys-enige LANGUAGES CXX)

set(CMAKE_AUTOMOC ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)
find_package(OpenGL REQUIRED)

find_path(ASSIMP_INCLUDE_DIR assimp/Importer.hpp REQUIRED)
find_library(ASSIMP_LIBRARY NAMES assimp REQUIRED)

set(PROJECT_SOURCES
        main.cpp
        mainwindow.cpp
        glsimulation.cpp
        body.cpp
        world.cpp
        camera.cpp
        ShadowMapTech.cpp
)

add_executable(Qt-opengl-phys-enige
    ${PROJECT_SOURCES}
)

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
    target_compile_options(Qt-opengl-phys-enige PRIVATE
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
)
