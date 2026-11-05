cmake_minimum_required(VERSION 3.16)
project(Aether2D VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra -pedantic)
endif()

file(GLOB_RECURSE AETHER_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(aether2d STATIC ${AETHER_SOURCES})
target_include_directories(aether2d PUBLIC include)

# Ölçüm aracı: global operator new sayacı
add_library(alloc_counter STATIC tools/AllocCounter.cpp)
target_include_directories(alloc_counter PUBLIC tools)

file(GLOB AETHER_TESTS CONFIGURE_DEPENDS tests/*.cpp)
add_executable(aether_tests ${AETHER_TESTS})
target_link_libraries(aether_tests PRIVATE aether2d alloc_counter)

add_executable(aether_demo apps/demo_vize.cpp)
target_link_libraries(aether_demo PRIVATE aether2d)

add_executable(aether_deneyler apps/deneyler.cpp)
target_link_libraries(aether_deneyler PRIVATE aether2d alloc_counter)

add_executable(aether_benchmark apps/benchmark.cpp)
target_link_libraries(aether_benchmark PRIVATE aether2d)

add_executable(aether_sim apps/sim.cpp)
target_link_libraries(aether_sim PRIVATE aether2d)

# İsteğe bağlı SDL2 görüntüleyici
find_package(SDL2 QUIET)
if(SDL2_FOUND)
    add_executable(aether_viewer apps/viewer_sdl.cpp)
    target_link_libraries(aether_viewer PRIVATE aether2d SDL2::SDL2)
else()
    message(STATUS "SDL2 bulunamadi: aether_viewer derlenmeyecek")
endif()

enable_testing()
add_test(NAME aether_tests COMMAND aether_tests)
