cmake_minimum_required(VERSION 3.10)
project(eldercare_delivery)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavigationGoal.msg"
  "msg/NavigationCancel.msg"
  "msg/NavigationStatus.msg"
  "action/NavigateRoute.action"
  DEPENDENCIES geometry_msgs action_msgs)

# rosidl installs this Python package already. Overlay its runtime modules into
# that same directory instead of registering a second same-name ament target.
ament_get_python_install_dir(python_install_dir)
install(DIRECTORY ${PROJECT_NAME}/
  DESTINATION "${python_install_dir}/${PROJECT_NAME}"
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)

function(install_python_entry executable module)
  set(ENTRY_MODULE "${module}")
  configure_file(scripts/entry_point.py.in
    "${CMAKE_CURRENT_BINARY_DIR}/scripts/${executable}" @ONLY)
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/scripts/${executable}"
    DESTINATION lib/${PROJECT_NAME})
endfunction()

install_python_entry(grasp_runtime eldercare_delivery.runtime.supervisor)
install_python_entry(grasp_adapter eldercare_delivery.workflow.grasp_adapter)
install_python_entry(local_vision eldercare_delivery.perception.local_vision)
install_python_entry(delivery_coordinator eldercare_delivery.operator.coordinator)
install_python_entry(player eldercare_delivery.runtime.player)
install_python_entry(player_ready eldercare_delivery.runtime.player_ready)
install_python_entry(eldercare_navigation_executor eldercare_delivery.navigation.executor)
install_python_entry(eldercare_navigation_demo eldercare_delivery.navigation.demo)
install_python_entry(aimdk_velocity_bridge eldercare_delivery.navigation.velocity_bridge)
install_python_entry(localization_initializer eldercare_delivery.navigation.localization_initializer)
install_python_entry(navigation_startup_gate eldercare_delivery.navigation.startup_gate)
install_python_entry(wasd_teleop eldercare_delivery.navigation.teleop)
install_python_entry(upper_body_teleop eldercare_delivery.workflow.upper_body_teleop)

install(DIRECTORY launch config maps rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(delivery_tests test TIMEOUT 180)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
