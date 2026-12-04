cmake_minimum_required(VERSION 3.8)
project(tron2_monitor)
find_package(ament_cmake REQUIRED)
get_filename_component(repo_root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
include("${repo_root}/tron2_description/install_model.cmake")

install(DIRECTORY "${repo_root}/tron2_visualization/launch/" DESTINATION share/${PROJECT_NAME}/launch
        FILES_MATCHING PATTERN "*.launch.py")
install(FILES "${repo_root}/tron2_visualization/rviz/monitor.rviz"
              "${repo_root}/tron2_diagnostics/telemetry_health/sfyg.yaml"
              "${repo_root}/tron2_diagnostics/telemetry_health/analyzers.yaml"
              "${repo_root}/recording/bag_qos.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS "${repo_root}/tron2_telemetry/sdk_bridge/source_node.py"
                 "${repo_root}/tron2_diagnostics/telemetry_health/telemetry_health.py"
                 "${repo_root}/analysis/inspect_bag.py" DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(sdk_fields "${repo_root}/tron2_telemetry/sdk_bridge/test/test_sdk_fields.py")
  ament_add_pytest_test(telemetry_health "${repo_root}/tron2_diagnostics/telemetry_health/test_health.py")
endif()
ament_package()
