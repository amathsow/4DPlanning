project(preflight_plan)

cmake_minimum_required (VERSION 3.16)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE "RELEASE")
ENDIF()

include_directories("inc" "inc/PIBT")

# Find Boost
find_package(Boost REQUIRED COMPONENTS program_options system filesystem)

# Find Eigen3 for PIBT
find_package (Eigen3 3.3 REQUIRED NO_MODULE)

include_directories( ${Boost_INCLUDE_DIRS} )

# Main application
file(GLOB MAIN_SOURCES "src/*.cpp" "src/PIBT/*.cpp")
list(REMOVE_ITEM MAIN_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/simulate_paths.cpp")
add_executable(preflight_plan ${MAIN_SOURCES})
target_link_libraries(preflight_plan ${Boost_LIBRARIES} Eigen3::Eigen)

# Simulation tool
add_executable(simulate_paths src/simulate_paths.cpp)
target_link_libraries(simulate_paths ${Boost_LIBRARIES})
