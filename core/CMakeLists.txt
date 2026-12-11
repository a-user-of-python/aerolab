cmake_minimum_required(VERSION 3.16)
project(aerolab_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(aerocore STATIC
    src/geometry.cpp
    src/aero.cpp
    src/lbm.cpp
    src/particles.cpp)
target_include_directories(aerocore PUBLIC include)
if(NOT EMSCRIPTEN)
    find_package(Threads REQUIRED)
    target_link_libraries(aerocore PUBLIC Threads::Threads)
endif()
if(MSVC)
    target_compile_options(aerocore PRIVATE /W4)
else()
    target_compile_options(aerocore PRIVATE -Wall -Wextra)
endif()

add_executable(aero_validation tests/validation.cpp)
target_link_libraries(aero_validation PRIVATE aerocore)

add_executable(aero_demo tests/demo.cpp)
target_link_libraries(aero_demo PRIVATE aerocore)
