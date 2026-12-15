cmake_minimum_required(VERSION 3.8)
project(phine_plugins)

# Allow AUTOMOC to process .hh files
cmake_policy(SET CMP0100 NEW)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ignition-cmake2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ign_find_package(ignition-plugin1 REQUIRED COMPONENTS register)
set(IGN_PLUGIN_VER ${ignition-plugin1_VERSION_MAJOR})

ign_find_package(ignition-gazebo6 REQUIRED)
set(IGN_GAZEBO_VER ${ignition-gazebo6_VERSION_MAJOR})
# Create the plugin (also adding auxiliary functions)
add_library(gNB_plugin SHARED src/gNB_plugin.cc src/aux_functions.cc)
set_property(TARGET gNB_plugin PROPERTY CXX_STANDARD 17)

# adding gazebo gazebo-plugin and ros libraries
ament_target_dependencies(gNB_plugin ignition-plugin${IGN_PLUGIN_VER} ignition-gazebo${IGN_GAZEBO_VER} rclcpp std_msgs)
target_link_libraries(gNB_plugin yaml-cpp)

add_library(UE_plugin SHARED src/UE_plugin.cc src/aux_functions.cc)
set_property(TARGET UE_plugin PROPERTY CXX_STANDARD 17)

# adding gazebo gazebo-plugin and ros libraries
ament_target_dependencies(UE_plugin ignition-plugin${IGN_PLUGIN_VER} ignition-gazebo${IGN_GAZEBO_VER} rclcpp std_msgs)
target_link_libraries(UE_plugin yaml-cpp)

# Stand-alone test of the config generation helpers (no Gazebo / docker needed)
if(BUILD_TESTING)
  add_executable(test_config_gen test/test_config_gen.cc src/aux_functions.cc)
  set_property(TARGET test_config_gen PROPERTY CXX_STANDARD 17)
  ament_target_dependencies(test_config_gen ignition-plugin${IGN_PLUGIN_VER} ignition-gazebo${IGN_GAZEBO_VER})
  target_link_libraries(test_config_gen yaml-cpp)
  set(RS5G_CONF_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../demo_containerized/oai/conf)
  if(EXISTS ${RS5G_CONF_DIR})
    add_test(NAME config_gen COMMAND test_config_gen ${RS5G_CONF_DIR})
  endif()
endif()

# ---- NetworkMonitor GUI Plugin ----
find_package(Qt5 REQUIRED COMPONENTS Core Quick)
ign_find_package(ignition-gui6 REQUIRED)
set(IGN_GUI_VER ${ignition-gui6_VERSION_MAJOR})

# Process Qt resource file (embeds QML into the shared library)
qt5_add_resources(NETWORK_MONITOR_QRC src/NetworkMonitor.qrc)

add_library(NetworkMonitor SHARED
  src/NetworkMonitor.cc
  ${NETWORK_MONITOR_QRC}
)
set_property(TARGET NetworkMonitor PROPERTY CXX_STANDARD 17)
set_target_properties(NetworkMonitor PROPERTIES AUTOMOC ON)

target_include_directories(NetworkMonitor PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(NetworkMonitor
  ignition-gui${IGN_GUI_VER}::ignition-gui${IGN_GUI_VER}
  ignition-plugin${IGN_PLUGIN_VER}::register
  Qt5::Core
  Qt5::Quick
)

# ---- gNBPowerPlugin GUI Plugin ----
qt5_add_resources(GNB_POWER_QRC src/gNBPowerPlugin.qrc)

add_library(gNBPowerPlugin SHARED
  src/gNBPowerPlugin.cc
  ${GNB_POWER_QRC}
)
set_property(TARGET gNBPowerPlugin PROPERTY CXX_STANDARD 17)
set_target_properties(gNBPowerPlugin PROPERTIES AUTOMOC ON)

target_include_directories(gNBPowerPlugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(gNBPowerPlugin
  ignition-gui${IGN_GUI_VER}::ignition-gui${IGN_GUI_VER}
  ignition-plugin${IGN_PLUGIN_VER}::register
  Qt5::Core
  Qt5::Quick
)

# ---- UePowerPlugin GUI Plugin ----
qt5_add_resources(UE_POWER_QRC src/UePowerPlugin.qrc)

add_library(UePowerPlugin SHARED
  src/UePowerPlugin.cc
  ${UE_POWER_QRC}
)
set_property(TARGET UePowerPlugin PROPERTY CXX_STANDARD 17)
set_target_properties(UePowerPlugin PROPERTIES AUTOMOC ON)

target_include_directories(UePowerPlugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(UePowerPlugin
  ignition-gui${IGN_GUI_VER}::ignition-gui${IGN_GUI_VER}
  ignition-plugin${IGN_PLUGIN_VER}::register
  Qt5::Core
  Qt5::Quick
)

# Install the plugins
install(TARGETS
UE_plugin gNB_plugin NetworkMonitor gNBPowerPlugin UePowerPlugin
  DESTINATION lib/${PROJECT_NAME})

ament_package()
