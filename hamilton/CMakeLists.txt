add_library(hamilton STATIC
    # math
    src/math/vec_3.cpp
    src/math/math_3.cpp
    src/math/quaternion.cpp

    # dynamics
    src/dynamics/rigid_body.cpp
    src/dynamics/integrator.cpp
    src/dynamics/world.cpp

    # collision
    src/collision/shape.cpp
    src/collision/broad_phase.cpp
    src/collision/narrow_phase.cpp
    src/collision/contact_solver.cpp
)

add_library(hamilton::hamilton ALIAS hamilton)

target_include_directories(hamilton
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(hamilton PUBLIC cxx_std_17)

if(MSVC)
    target_compile_options(hamilton PRIVATE /W4)
else()
    target_compile_options(hamilton PRIVATE -Wall -Wextra -Wpedantic)
endif()