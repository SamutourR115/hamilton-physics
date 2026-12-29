include(FetchContent)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        5.5
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)   # do not build the raylib examples
FetchContent_MakeAvailable(raylib)

add_executable(viewer main.cpp)
add_executable(dzhanibekov dzhanibekov.cpp)
add_executable(ball boucing_ball.cpp)
target_link_libraries(dzhanibekov PRIVATE hamilton::hamilton raylib)


target_link_libraries(viewer
    PRIVATE
        hamilton::hamilton
        raylib
)