cmake_minimum_required(VERSION 3.12.2)
project(bluerov2_gz)

find_package(ament_cmake_auto REQUIRED)

# Update GZ_SIM_RESOURCE_PATH
# Reference: https://colcon.readthedocs.io/en/released/developer/environment.html#dsv-files
ament_environment_hooks(hooks/setup.dsv)

ament_auto_find_build_dependencies()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(heavy_dir ${CMAKE_CURRENT_SOURCE_DIR}/models/bluerov2_heavy)
set(generator ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_model.py)
set(heavy_sdf ${CMAKE_CURRENT_BINARY_DIR}/bluerov2_heavy.sdf)
add_custom_command(
  OUTPUT ${heavy_sdf}
  COMMAND ${Python3_EXECUTABLE} ${generator}
          ${heavy_dir}/model.sdf.in ${heavy_sdf} ${heavy_dir}/configs.yaml
  DEPENDS ${generator} ${heavy_dir}/model.sdf.in ${heavy_dir}/configs.yaml
  VERBATIM)
add_custom_target(generate_heavy_model ALL DEPENDS ${heavy_sdf})

install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models
  PATTERN bluerov2_heavy EXCLUDE)
install(DIRECTORY ${heavy_dir}/ DESTINATION share/${PROJECT_NAME}/models/bluerov2_heavy
  PATTERN model.sdf EXCLUDE PATTERN model.sdf.in EXCLUDE)
install(FILES ${heavy_sdf} DESTINATION share/${PROJECT_NAME}/models/bluerov2_heavy
  RENAME model.sdf)
ament_auto_package(INSTALL_TO_SHARE worlds)
