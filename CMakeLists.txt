################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(sllidar_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(MSVC)
  add_compile_definitions(
    _USE_MATH_DEFINES
  )
endif()

set(SLLIDAR_SDK_PATH "./sdk/")

file(GLOB SLLIDAR_SDK_SRC
  "${SLLIDAR_SDK_PATH}/src/arch/linux/*.cpp"
  "${SLLIDAR_SDK_PATH}/src/hal/*.cpp"
  "${SLLIDAR_SDK_PATH}/src/*.cpp"
  "${SLLIDAR_SDK_PATH}/src/dataunpacker/*.cpp"
  "${SLLIDAR_SDK_PATH}/src/dataunpacker/unpacker/*.cpp"
)

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

################################################################################
# Build
################################################################################
include_directories(
  ${SLLIDAR_SDK_PATH}/include
  ${SLLIDAR_SDK_PATH}/src
  ${Boost_INCLUDE_DIRS}
)

add_executable(sllidar_node src/sllidar_node.cpp ${SLLIDAR_SDK_SRC})
# target_link_libraries(sllidar_node ${ament_cmake_LIBRARIES})
ament_target_dependencies(sllidar_node
  rclcpp
  std_srvs
  sensor_msgs
)

add_executable(sllidar_client src/sllidar_client.cpp)
ament_target_dependencies(sllidar_client
  rclcpp
  std_srvs
  sensor_msgs
)
################################################################################
# Install
################################################################################
install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS sllidar_node sllidar_client
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

################################################################################
# Macro for ament package
################################################################################
ament_export_dependencies(rclcpp)
ament_export_dependencies(std_msgs)
ament_export_dependencies(sensor_msgs)
ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The image's pip anyio ships a pytest plugin that breaks apt pytest.
  ament_add_pytest_test(test_a2m8_launch test/test_a2m8_launch.py
    ENV "PYTEST_ADDOPTS=-p no:anyio")

  # Lint only Thornbots files: Slamtec's sdk/, src/ and launch/ stay as upstream
  # ships them, so merges from Slamtec stay clean. see AGENTS.md
  file(GLOB_RECURSE _upstream RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}
    sdk/*
    src/sllidar_node.cpp
    src/sllidar_client.cpp
    launch/*sllidar_*.py
  )
  # flake8 splits excludes on whitespace, so "sllidar_a2m12_launch .py" needs a pattern.
  set(AMENT_LINT_AUTO_FILE_EXCLUDE ${_upstream} "launch/sllidar_a2m12_launch*")
  # ament_copyright wants a CONTRIBUTING.md and a LICENSE it recognizes; upstream has neither.
  set(AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # The node against a scripted driver; only the SDK's driver factory is replaced.
  find_package(ament_cmake_gtest REQUIRED)
  set(_test_sdk ${SLLIDAR_SDK_SRC})
  list(FILTER _test_sdk EXCLUDE REGEX "/sl_lidar_driver\\.cpp$")
  ament_add_gtest(test_sllidar_node test/test_sllidar_node.cpp test/sdk_driver.cpp ${_test_sdk})
  ament_target_dependencies(test_sllidar_node rclcpp std_srvs sensor_msgs)
endif()

ament_package()
