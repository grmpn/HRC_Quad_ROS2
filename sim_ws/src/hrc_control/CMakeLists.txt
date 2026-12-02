cmake_minimum_required(VERSION 3.8)
project(hrc_control)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
set(POLICY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../policy")
ament_python_install_module("${POLICY_DIR}/onnx_policy.py")
install(DIRECTORY "${POLICY_DIR}/" DESTINATION share/${PROJECT_NAME}/policy
  FILES_MATCHING PATTERN "*.onnx" PATTERN "*.json" PATTERN "*.py"
  PATTERN "SHA256SUMS" PATTERN "README.md" PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/commissioning_node scripts/calibration_node scripts/safety_node scripts/sim_node scripts/rl_policy_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch model DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES requirements-rl.txt DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(control_core test/test_core.py)
  ament_add_pytest_test(rl_policy test/test_rl_policy.py)
endif()
ament_package()
