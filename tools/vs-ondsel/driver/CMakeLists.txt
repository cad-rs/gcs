# The OndselSolver side of tools/vs-ondsel, built against OndselSolver's
# source (LGPL; not part of gcs, not in its workspace or package):
#
#     cmake -S tools/vs-ondsel/driver -B <build> -G Ninja -DCMAKE_BUILD_TYPE=Release \
#         -DONDSEL_SOURCE=<a clone of https://github.com/FreeCAD/OndselSolver>
#     cmake --build <build>
cmake_minimum_required(VERSION 3.16)
project(ondsel_run CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

if(NOT ONDSEL_SOURCE)
    message(FATAL_ERROR "set ONDSEL_SOURCE to a clone of OndselSolver")
endif()

add_subdirectory(${ONDSEL_SOURCE} ondsel)
add_executable(ondsel-run main.cpp)
target_include_directories(ondsel-run PRIVATE ${ONDSEL_SOURCE})
target_link_libraries(ondsel-run PRIVATE OndselSolver)
