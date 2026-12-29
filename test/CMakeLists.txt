include(FetchContent)

# GoogleTest: downloaded automatically at configure time
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)  # only needed on Windows
FetchContent_MakeAvailable(googletest)

# Eigen: must be installed on your machine (macOS: brew install eigen)
find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(hamilton_tests
    math/test_vec3.cpp
    math/test_mat3.cpp
    math/test_quaternion.cpp
    math/test_eigen_oracle.cpp
    dynamics/test_integrator.cpp
    dynamics/test_rigid_body.cpp
    collision/test_narrow_phase.cpp
    collision/test_contact_solver.cpp
)

target_link_libraries(hamilton_tests
    PRIVATE
        hamilton::hamilton
        GTest::gtest_main
        Eigen3::Eigen
)

include(GoogleTest)
gtest_discover_tests(hamilton_tests)