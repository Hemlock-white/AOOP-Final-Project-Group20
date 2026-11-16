cmake_minimum_required(VERSION 3.0.2)
project(nav_pkg)

find_package(catkin REQUIRED COMPONENTS
  roscpp
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# -------------------------------------------------------------------
# Example C++ target (uncomment when you add your .cpp files)
# -------------------------------------------------------------------
# add_executable(${PROJECT_NAME}_node src/nav_pkg_node.cpp)
# target_link_libraries(${PROJECT_NAME}_node ${catkin_LIBRARIES})
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# Install resource folders (launch, config, maps, rviz)
install(DIRECTORY launch/ config/ maps/ rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)