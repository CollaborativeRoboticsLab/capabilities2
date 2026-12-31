cmake_minimum_required(VERSION 3.16)
project(capabilities2_runner)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(capabilities2_msgs REQUIRED)
find_package(capabilities2_events REQUIRED)

include_directories(
  include
)

add_library(${PROJECT_NAME} SHARED
  src/dummy_runner.cpp
  src/launch_runner.cpp
  src/system/system_runners.cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_action
  lifecycle_msgs
  pluginlib
  capabilities2_msgs
  capabilities2_events
)

pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# install capability interfaces and providers
install(DIRECTORY interfaces
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY providers
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)

  ament_add_gtest(launch_runner_test
    test/test_launch_runner.cpp
  )
  if(TARGET launch_runner_test)
    target_include_directories(launch_runner_test PUBLIC include)
    target_link_libraries(launch_runner_test ${PROJECT_NAME})
    ament_target_dependencies(launch_runner_test
      rclcpp
      rclcpp_action
      lifecycle_msgs
      std_msgs
      capabilities2_msgs
      capabilities2_events
    )
  endif()

  ament_add_gtest(action_runner_test
    test/test_action_runner.cpp
  )
  if(TARGET action_runner_test)
    target_include_directories(action_runner_test PUBLIC include)
    target_link_libraries(action_runner_test ${PROJECT_NAME})
    ament_target_dependencies(action_runner_test
      rclcpp
      rclcpp_action
      capabilities2_msgs
      capabilities2_events
    )
  endif()

  ament_add_gtest(service_runner_test
    test/test_service_runner.cpp
  )
  if(TARGET service_runner_test)
    target_include_directories(service_runner_test PUBLIC include)
    target_link_libraries(service_runner_test ${PROJECT_NAME})
    ament_target_dependencies(service_runner_test
      rclcpp
      capabilities2_msgs
      capabilities2_events
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(lifecycle_msgs)

ament_package()
